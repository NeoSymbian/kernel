// SPDX-License-Identifier: Apache-2.0
//
// qcom_venus.cpp -- Venus, the video codec (DTB video-codec@aa00000 "qcom,sdm845-venus-v2", docs hardware/venus.md
// VN1-VN2): its power (bandwidth votes, GCC branches, the VIDEO_CC GDSCs and clocks) and its firmware, loaded by
// TrustZone (PAS 9) into the venus carve-out 0x94800000 + 5 MB. Nothing here runs at boot: the user side starts it
// through HAL 0x4e2c (VENUSD.EXE, NeoSymbian/neohw), so a failure can't stop the phone booting.
// Facts (offsets, order, values) from Linux drivers/clk/qcom/videocc-sdm845.c, gdsc.c, gcc-sdm845.c,
// drivers/media/platform/qcom/venus/{core.c,firmware.c,pm_helpers.c,hfi_venus_io.h} and the sdm670 interconnect
// data; the code is ours.
// shortcut: venus_clk_src stays on XO (19.2 MHz), as Linux leaves it until a session sets a rate; video PLL0 (Fabia,
// 100-533 MHz) comes with decoding (VN5).
// shortcut: no CX rail vote; the CPUs' and display's keep CX above Venus's LOW_SVS at 100 MHz. Add one with VN5.
#include <kernel/kern_priv.h>
#include <platform.h>
#include "board.h"
#include "qcom_rpmh.h"
#include "qcom_scm.h"
#include "qcom_pas.h"
#include "qcom_venus.h"
#include "a64_device.h"

const TUint32 KGcc = 0x00100000, KVideoCc = 0x0ab00000, KVenus = 0x0aa00000;
const TUint32 KVenusPhys = 0x94800000, KVenusSize = 0x00500000;	// DTB venus@94800000, no-map
const TUint32 KPasVenus = 9;									// Linux VENUS_PAS_ID
// VIDEO_CC: GDSCs (their CFG register at +4), the venus_clk_src RCG, clock branches (CBCRs)
enum { EVenusGdsc = 0x814, EVcodec0Gdsc = 0x874, EVenusRcg = 0x7f0, ECtlCore = 0x850, ECtlAxi = 0x910, EAhb = 0x9b0,
	EVcodec0Core = 0x890, EVcodec0Axi = 0x930 };
// GCC: video AHB and XO (Linux keeps both always on), video AXI (a voted branch: no reliable status)
enum { EGccVideoAhb = 0xb004, EGccVideoAxi = 0xb01c, EGccVideoXo = 0xb028 };
// Venus registers: the wrapper's version and CPU status, the firmware's control status
enum { EWrapperHwVersion = 0xe0000, EWrapperCpuStatus = 0xe2014, ECtrlStatus = 0xd204c };
// GDSCR bits (gdsc.c): power on, SW collapse, HW control, SW override, the wait fields; CFG: power-up complete
const TUint32 KPwrOn = 1u << 31, KCollapse = 1, KHwCtrl = 2, KSwOverride = 4, KWaits = 0xfff000;
const TUint32 KWaitVals = 2u << 20 | 8u << 16 | 2u << 12, KPowerUpDone = 1u << 16;
const TUint32 KRetain = 1u << 14 | 1u << 13;					// a CBCR's RETAIN_MEM | RETAIN_PERIPH
const TUint32 KClkOff = 1u << 31;

static volatile TUint32& G(TUint32 aOff) { return *(volatile TUint32*)A64_Io(KGcc + aOff); }
static volatile TUint32& V(TUint32 aOff) { return *(volatile TUint32*)A64_Io(KVideoCc + aOff); }
static volatile TUint32& W(TUint32 aOff) { return *(volatile TUint32*)A64_Io(KVenus + aOff); }

static TInt Step, Error;										// 0 off, 1 powered + loading, 2 running
static TBool Powered, Vcodec0;

static TBool Wait(volatile TUint32& aReg, TUint32 aMask, TBool aSet)	// up to ~2 ms (Linux's GDSC poll limit)
	{
	for (TInt i = 0; i < 200; ++i)
		{
		if (!(aReg & aMask) == !aSet)
			return ETrue;
		Kern::NanoWait(10000);
		}
	return EFalse;
	}

static TInt Fail(TInt aErr, const char* aWhat)
	{
	Error = aErr;
	Kern::Printf("[venus] step %d: %s -> %d", Step, aWhat, aErr);
	return aErr;
	}

static TInt Branch(volatile TUint32& aCbcr, const char* aName)	// enable, then CLK_OFF clear
	{
	aCbcr |= 1;
	if ((aCbcr & KHwCtrl) || Wait(aCbcr, KClkOff, EFalse))		// HW-gated: CLK_OFF means idle (Linux skips the check)
		return KErrNone;
	Kern::Printf("[venus] clock %s stays off (cbcr %08x)", aName, (TUint32)aCbcr);
	return KErrTimedOut;
	}

// gdsc_init then gdsc_enable: SW control with the default waits, SW_COLLAPSE off, POWER_UP_COMPLETE in CFG; the
// domain's memories kept across collapse (aCxcs: its clocks' CBCRs)
static TInt GdscOn(TUint32 aGdscr, TUint32 aCxc0, TUint32 aCxc1)
	{
	V(aGdscr) = (V(aGdscr) & ~(KHwCtrl | KSwOverride | KWaits)) | KWaitVals;
	V(aGdscr) &= ~KCollapse;
	if (!Wait(V(aGdscr + 4), KPowerUpDone, ETrue))
		{
		Kern::Printf("[venus] gdsc %03x: no power-up (gdscr %08x cfg %08x)", aGdscr, (TUint32)V(aGdscr),
			(TUint32)V(aGdscr + 4));
		return KErrTimedOut;
		}
	V(aCxc0) |= KRetain;
	V(aCxc1) |= KRetain;
	Kern::NanoWait(1000);										// no clock within 400 ns of the memories' power
	return KErrNone;
	}

static void GdscOff(TUint32 aGdscr)
	{
	V(aGdscr) &= ~KHwCtrl;
	V(aGdscr) |= KCollapse;
	Wait(V(aGdscr), KPwrOn, EFalse);
	}

// Linux venus_runtime_resume + core_power_v4: interconnects, then the venus GDSC, then core/iface/bus clocks
static TInt PowerOn()
	{
	if (Powered)
		return KErrNone;
	// video-mem: qxm_venus0 (BCM MM3) -> qns2_mem_noc (MM2), 32-byte ports, Linux's 20000 kbps. Not the shared
	// SH0/MC0 (DDR) or CN0 (cpu-cfg): the CPUs keep those up, and our small numbers would lower them (qcom_ipa.cpp).
	// shortcut: no aggregation with other MM3/MM2 users (there are none yet); decode bandwidth comes with VN5.
	TInt r = Bcm_Vote("MM3", 2500, 0, 32);
	if (r == KErrNone)
		r = Bcm_Vote("MM2", 2500, 0, 32);
	if (r != KErrNone)
		return Fail(r, "bandwidth vote");
	if (Branch(G(EGccVideoAhb), "gcc video ahb") != KErrNone || Branch(G(EGccVideoXo), "gcc video xo") != KErrNone)
		return Fail(KErrTimedOut, "gcc clocks");
	G(EGccVideoAxi) |= 1;
	Kern::Printf("[venus] gcc: ahb %08x axi %08x xo %08x", (TUint32)G(EGccVideoAhb), (TUint32)G(EGccVideoAxi),
		(TUint32)G(EGccVideoXo));
	if ((r = GdscOn(EVenusGdsc, ECtlCore, ECtlAxi)) != KErrNone)
		return Fail(r, "venus gdsc");
	V(EVenusRcg + 4) = 0;										// CFG: source 0 = XO, divider bypassed
	V(EVenusRcg) |= 1;											// UPDATE, until it latches
	if (!Wait(V(EVenusRcg), 1, EFalse))
		return Fail(KErrTimedOut, "venus_clk_src");
	if (Branch(V(ECtlCore), "core") != KErrNone || Branch(V(EAhb), "iface") != KErrNone ||
		Branch(V(ECtlAxi), "bus") != KErrNone)
		return Fail(KErrTimedOut, "core clocks");
	Powered = ETrue;
	Kern::Printf("[venus] powered: gdsc %08x rcg %08x/%08x; wrapper version %08x", (TUint32)V(EVenusGdsc),
		(TUint32)V(EVenusRcg), (TUint32)V(EVenusRcg + 4), (TUint32)W(EWrapperHwVersion));
	return KErrNone;
	}

// Linux poweron_coreid / poweroff_coreid (vcodec_control_v4 through genpd's HW mode): SW-on, clocks, then the GDSC
// handed to the firmware, which collapses it between frames
static TInt VcodecPower(TBool aOn)
	{
	if (!Powered)
		return KErrNotReady;
	if (aOn == Vcodec0)
		return KErrNone;
	if (aOn)
		{
		TInt r = GdscOn(EVcodec0Gdsc, EVcodec0Core, EVcodec0Axi);
		if (r == KErrNone && (Branch(V(EVcodec0Core), "vcodec0 core") != KErrNone ||
			Branch(V(EVcodec0Axi), "vcodec0 bus") != KErrNone))
			r = KErrTimedOut;
		if (r != KErrNone)
			return r;
		V(EVcodec0Gdsc) |= KHwCtrl;
		Kern::NanoWait(1000);									// as gdsc_enable: let it cycle before anyone polls
		}
	else
		{
		V(EVcodec0Gdsc) &= ~KHwCtrl;							// back to SW before its clocks go
		Wait(V(EVcodec0Gdsc), KPwrOn, ETrue);
		V(EVcodec0Core) &= ~1u;
		V(EVcodec0Axi) &= ~1u;
		GdscOff(EVcodec0Gdsc);
		}
	Vcodec0 = aOn;
	Kern::Printf("[venus] vcodec0 %s: gdsc %08x", aOn ? "on" : "off", (TUint32)V(EVcodec0Gdsc));
	return KErrNone;
	}

static void PowerOff()
	{
	if (!Powered)
		return;
	VcodecPower(EFalse);
	V(ECtlAxi) &= ~1u;
	V(EAhb) &= ~1u;
	V(ECtlCore) &= ~1u;
	GdscOff(EVenusGdsc);
	Bcm_Vote("MM2", 0, 0, 32);									// the keepalive minimum
	Bcm_Vote("MM3", 0, 0, 32);
	Powered = EFalse;
	Kern::Printf("[venus] powered off: gdsc %08x", (TUint32)V(EVenusGdsc));
	}

// Linux qcom_scm_mem_protect_video_var with sdm845_res_v2's ranges: content protection covers device addresses
// [0, 0x70800000), its non-pixel part [0x01000000, 0x25800000); non-secure buffers live above (VN3)
static TInt ProtectVideo()
	{
	TUint64 args[4] = { 0, 0x70800000, 0x01000000, 0x24800000 };
	TUint64 res[3] = { 0, 0, 0 };
	TInt r = Scm_Call(0x0c, 0x08, 4, args, 4, res);				// QCOM_SCM_SVC_MP, MP_VIDEO_VAR, 4 values
	if (r == KErrNone && res[0])
		r = KErrGeneral;
	Kern::Printf("[venus] mem_protect_video_var -> %d (x1 %d, tz %d)", r, (TInt)res[0],
		r != KErrNone ? (TInt)Scm_LastError : 0);
	return r;
	}

static TInt Load(TInt aOp, TInt aSegment, TUint32 aOffset, const TUint8* aData, TUint32 aLen)
	{
	TInt r;
	switch (aOp)
		{
	case 0:
		if (Step)
			return KErrInUse;									// stop (op 4) first
		Step = 1;
		Error = 0;
		if ((r = PowerOn()) != KErrNone)
			return r;
		if ((r = Pas_Begin(KPasVenus, aData, aLen, KVenusPhys, KVenusSize)) != KErrNone)
			return Fail(r, "pas begin");						// KErrInUse: another PAS load (the ADSP) runs
		return KErrNone;
	case 1:
		if (Step != 1 || Error)
			return KErrNotReady;
		if ((r = Pas_Segment(aSegment, aOffset, aData, aLen)) != KErrNone)
			{
			Pas_Abort();
			return Fail(r, "pas segment");
			}
		return KErrNone;
	case 2:
		if (Step != 1 || Error)
			return KErrNotReady;
		if ((r = Pas_End()) != KErrNone)
			return Fail(r, "auth_and_reset");
		if ((r = ProtectVideo()) != KErrNone)
			{
			Pas_Shutdown(KPasVenus);							// as Linux venus_boot
			return Fail(r, "mem_protect_video_var");
			}
		Step = 2;
		Kern::Printf("[venus] running: wrapper version %08x cpu status %08x ctrl status %08x",
			(TUint32)W(EWrapperHwVersion), (TUint32)W(EWrapperCpuStatus), (TUint32)W(ECtrlStatus));
		return KErrNone;
	case 4:
		{
		// a failed step already let go of the loader (Pas_Begin/Pas_End/Fail paths); a load half-way still owns it
		r = KErrNone;
		if (Step == 1 && !Error)
			Pas_Abort();
		else if (Step == 2)
			r = Pas_Shutdown(KPasVenus);
		Kern::Printf("[venus] stop: PAS shutdown (step %d) -> %d", Step, r);
		if (r != KErrNone && Step == 2)
			return Error = r;									// still running: keep it powered
		PowerOff();
		Step = 0;
		Error = 0;
		return KErrNone;
		}
	case 5:
		return VcodecPower(aOffset != 0);
		}
	return KErrArgument;
	}

struct SIo { TUint32 iA, iB, iLen, iBuf; };

TInt Venus_Hal(TAny* a1, TAny*)
	{
	if (!Kern::CurrentThreadHasCapability(ECapabilityCommDD, __PLATSEC_DIAGNOSTIC_STRING("NeoSymbian Venus")))
		return KErrPermissionDenied;
	SIo io;
	kumemget32(&io, a1, sizeof(io));
	TInt op = io.iA & 0xff;
	if (op == 3)
		{
		SIo out = { (TUint32)Step, (TUint32)Error, Powered ? (TUint32)W(EWrapperHwVersion) : 0,
			Powered ? (TUint32)W(ECtrlStatus) : 0 };
		kumemput32(a1, &out, sizeof(out));
		return KErrNone;
		}
	if (io.iLen > 0x10000)
		return KErrArgument;
	TUint8* k = NULL;
	if (io.iLen)
		{
		NKern::ThreadEnterCS();
		k = (TUint8*)Kern::Alloc(io.iLen);
		NKern::ThreadLeaveCS();
		if (!k)
			return KErrNoMemory;
		kumemget(k, (const TAny*)io.iBuf, io.iLen);
		}
	TInt r = Load(op, io.iA >> 8, io.iB, k, io.iLen);
	NKern::ThreadEnterCS();
	Kern::Free(k);
	NKern::ThreadLeaveCS();
	return r;
	}

static TA64DevState VenusStatus(TDes8& aDetail)
	{
	static const char* const KSteps[] = { "off (VENUSD loads it)", "loading", "running (firmware up)" };
	A64Device_Format(aDetail, "%s", KSteps[Step >= 0 && Step <= 2 ? Step : 0]);
	if (Error)
		{
		A64Device_Format(aDetail, "; failed: %d", Error);
		return EA64DevError;
		}
	return Step == 0 ? EA64DevOff : Step == 2 ? EA64DevPartial : EA64DevStarting;	// partial: no HFI yet (VN4)
	}
A64_DEVICE("venus", "Video codec (Venus)", "qcom_venus", VenusStatus);

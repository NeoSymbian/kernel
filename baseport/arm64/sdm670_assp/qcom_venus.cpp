// SPDX-License-Identifier: Apache-2.0
//
// qcom_venus.cpp -- Venus, the video codec (DTB video-codec@aa00000 "qcom,sdm845-venus-v2", docs hardware/venus.md
// VN1-VN4): its power (bandwidth votes, GCC branches, the VIDEO_CC GDSCs and clocks) and its firmware, loaded by
// TrustZone (PAS 9) into the venus carve-out 0x94800000 + 5 MB (VN1-VN2); its SMMU context and DMA buffers (VN3-VN4:
// shared chunks, physically contiguous, mapped at IOVAs in 0x80000000-0xdfffffff), its interrupt (SPI 174) and its
// registers for the HFI driver in user space. Nothing here runs at boot: the user side starts it through HAL 0x4e2c
// (VENUSD.EXE, NeoSymbian/neohw), so a failure can't stop the phone booting.
// Facts (offsets, order, values) from Linux drivers/clk/qcom/videocc-sdm845.c, gdsc.c, gcc-sdm845.c,
// drivers/media/platform/qcom/venus/{core.c,firmware.c,pm_helpers.c,hfi_venus_io.h} and the sdm670 interconnect
// data; the code is ours.
// venus_clk_src runs on XO (19.2 MHz) until VENUSD asks for decode speed (op 13): video PLL0 (Fabia) at 400 MHz / 4 =
// 100 MHz, Linux's rate for 1080p30 (WB10h).
// shortcut: one decode level (100 MHz, the 1080p30 vote); Linux's 200-533 MHz steps come with 1080p60 or 4K.
// shortcut: no CX rail vote; the CPUs' and display's keep CX above Venus's LOW_SVS at 100 MHz. Add one with VN5.
#include <kernel/kern_priv.h>
#include <kernel/cache.h>
#include <platform.h>
#include "board.h"
#include "qcom_rpmh.h"
#include "qcom_scm.h"
#include "qcom_pas.h"
#include "qcom_venus.h"
#include "qcom_smmu.h"
#include "a64_device.h"
#include "a64_dbgmon.h"
#include "a64_mutex.h"
#include "a64_platform.h"

const TUint32 KGcc = 0x00100000, KVideoCc = 0x0ab00000, KVenus = 0x0aa00000;
const TUint32 KVenusPhys = 0x94800000, KVenusSize = 0x00500000;	// DTB venus@94800000, no-map
const TUint32 KPasVenus = 9;									// Linux VENUS_PAS_ID
// VIDEO_CC: GDSCs (their CFG register at +4), the venus_clk_src RCG, clock branches (CBCRs)
enum { EVenusGdsc = 0x814, EVcodec0Gdsc = 0x874, EVenusRcg = 0x7f0, ECtlCore = 0x850, ECtlAxi = 0x910, EAhb = 0x9b0,
	EVcodec0Core = 0x890, EVcodec0Axi = 0x930 };
// GCC: video AHB and XO (Linux keeps both always on), video AXI (a voted branch: no reliable status)
enum { EGccVideoAhb = 0xb004, EGccVideoAxi = 0xb01c, EGccVideoXo = 0xb028 };
// VIDEO_CC video PLL0, a Fabia PLL (clk-alpha-pll.c): MODE, L, USER_CTL, OPMODE, FRAC (the 16-bit alpha)
enum { EPll0 = 0x42c, EPllL = EPll0 + 0x4, EPllUserCtl = EPll0 + 0xc, EPllOpmode = EPll0 + 0x2c,
	EPllFrac = EPll0 + 0x38 };
const TUint32 KPllOutCtrl = 1, KPllResetN = 1u << 2, KPllFsmEna = 1u << 20, KPllUpdateBypass = 1u << 23;
const TUint32 KPllLockDet = 1u << 31, KPllOuts = 7, KPllRun = 1;
// 400 MHz = 19.2 MHz * (0x14 + 0xd556 / 2^16): alpha_pll_round_rate's L and alpha (rounded up) for the rate
// venus_clk_src's 100 MHz entry asks of its parent (F(100000000, P_VIDEO_PLL0_OUT_MAIN, 4), CLK_SET_RATE_PARENT)
const TUint32 KPllL = 0x14, KPllAlpha = 0xd556;
const TUint32 KRcgXo = 0, KRcgPll0Div4 = 1u << 8 | 7;			// CFG: SRC_SEL 1 = PLL0, SRC_DIV 2 * 4 - 1
// Venus registers: the wrapper's version, interrupt status/clear and CPU status, the firmware's control status, the
// A2H soft interrupt's clear (hfi_venus_io.h: CPU_CS at 0xd2000, the wrapper at 0xe0000)
enum { EWrapperHwVersion = 0xe0000, EWrapperIntrStatus = 0xe000c, EWrapperIntrClear = 0xe0014,
	EWrapperCpuStatus = 0xe2014, ECtrlStatus = 0xd204c, EA2hSoftIntClr = 0xd201c };
const TUint32 KRegsSize = 0xff000;								// bonito's I/O map of Venus
const TUint32 KIntId = 32 + 174;								// DTB interrupts <GIC_SPI 174 IRQ_TYPE_LEVEL_HIGH>
// VN3: the SMMU streams (DTB iommus <0x10a0 0x8>, <0x10b0 0x0>, as exact matches) and the IOVA window: Venus
// addresses 32 bits below 0xe0000000 (Linux dma_mask), and [0, 0x70800000) is content-protected (ProtectVideo)
static const TUint32 KStreams[] = { 0x10a0, 0x10a8, 0x10b0 };
const TUint32 KWindow = 0x80000000, KWindowEnd = 0xe0000000, KBufMax = 0x10000000;
// GDSCR bits (gdsc.c): power on, SW collapse, HW control, SW override, the wait fields; CFG: power-up complete
const TUint32 KPwrOn = 1u << 31, KCollapse = 1, KHwCtrl = 2, KSwOverride = 4, KWaits = 0xfff000;
const TUint32 KWaitVals = 2u << 20 | 8u << 16 | 2u << 12, KPowerUpDone = 1u << 16;
const TUint32 KRetain = 1u << 14 | 1u << 13;					// a CBCR's RETAIN_MEM | RETAIN_PERIPH
const TUint32 KClkOff = 1u << 31;

static volatile TUint32& G(TUint32 aOff) { return *(volatile TUint32*)A64_Io(KGcc + aOff); }
static volatile TUint32& V(TUint32 aOff) { return *(volatile TUint32*)A64_Io(KVideoCc + aOff); }
static volatile TUint32& W(TUint32 aOff) { return *(volatile TUint32*)A64_Io(KVenus + aOff); }

static TInt Step, Error;										// 0 off, 1 powered + loading, 2 running
static TInt Level;												// op 13: 0 XO + keepalive vote, 1 100 MHz + decode
static volatile TBool Powered;									// read by the ISR
static TBool Vcodec0;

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

// video-mem: qxm_venus0 (BCM MM3) -> qns2_mem_noc (MM2), 32-byte ports. Not the shared SH0/MC0 (DDR) or CN0
// (cpu-cfg): the CPUs keep those up, and our small numbers would lower them (qcom_ipa.cpp).
// shortcut: no aggregation with other MM3/MM2 users (there are none yet).
static TInt Votes(TUint32 aAvgKBps, TUint32 aPeakKBps)
	{
	TInt r = Bcm_Vote("MM3", aAvgKBps, aPeakKBps, 32);
	return r == KErrNone ? Bcm_Vote("MM2", aAvgKBps, aPeakKBps, 32) : r;
	}

static TInt Rcg(TUint32 aCfg)									// venus_clk_src: CFG, then UPDATE until it latches
	{
	V(EVenusRcg + 4) = aCfg;
	V(EVenusRcg) |= 1;
	return Wait(V(EVenusRcg), 1, EFalse) ? KErrNone : KErrTimedOut;	// Linux update_config waits 500 us
	}

static void PllOff()											// alpha_pll_fabia_disable
	{
	V(EPll0) &= ~KPllOutCtrl;
	V(EPllUserCtl) &= ~KPllOuts;
	V(EPllOpmode) = 0;											// STANDBY
	}

// clk_fabia_pll_configure (L, alpha, UPDATE_BYPASS, RESET_N) with the 400 MHz L/alpha, then alpha_pll_fabia_enable:
// standby, RUN, LOCK_DET (Linux waits 1.5 ms), the main outputs, OUTCTRL. Programmed in standby, so no update latch.
static TInt PllOn()
	{
	if (V(EPll0) & KPllFsmEna)									// voted (FSM) mode: not how Linux runs this PLL
		return KErrNotSupported;
	PllOff();
	V(EPllL) = KPllL;
	V(EPllFrac) = KPllAlpha;
	V(EPll0) |= KPllUpdateBypass | KPllResetN;
	V(EPllOpmode) = KPllRun;
	if (!Wait(V(EPll0), KPllLockDet, ETrue))
		{
		Kern::Printf("[venus] video pll0 no lock: mode %08x opmode %08x", (TUint32)V(EPll0), (TUint32)V(EPllOpmode));
		PllOff();
		return KErrTimedOut;
		}
	V(EPllUserCtl) |= KPllOuts;
	V(EPll0) |= KPllOutCtrl;
	return KErrNone;
	}

// op 13 (Linux load_scale_v4 + the sdm845 decode table's 1080p30 row, 530000/659000 kbps): 1 = PLL0 on, venus_clk_src
// to it, the decode vote; 0 (or a failure on the way up) = XO, PLL0 off, the keepalive vote
static TInt SetLevel(TInt aLevel)
	{
	if (!Powered)
		return KErrNotReady;
	if (aLevel < 0 || aLevel > 1)
		return KErrArgument;
	if (aLevel == Level)
		return KErrNone;
	TInt r = KErrNone;
	if (aLevel)
		{
		r = PllOn();
		if (r == KErrNone && (r = Rcg(KRcgPll0Div4)) != KErrNone)
			Kern::Printf("[venus] venus_clk_src won't take PLL0: rcg %08x", (TUint32)V(EVenusRcg));
		if (r == KErrNone)
			r = Votes(66250, 82375);
		if (r == KErrNone)
			{
			Level = 1;
			Kern::Printf("[venus] clock 100 MHz: pll0 mode %08x l %x alpha %x, rcg %08x/%08x", (TUint32)V(EPll0),
				(TUint32)V(EPllL), (TUint32)V(EPllFrac), (TUint32)V(EVenusRcg), (TUint32)V(EVenusRcg + 4));
			return KErrNone;
			}
		}
	TInt down = Rcg(KRcgXo);									// back to XO before PLL0 stops
	PllOff();
	Votes(2500, 0);
	Level = 0;
	Kern::Printf("[venus] clock 19.2 MHz (rcg %d)%s", down, r != KErrNone ? ": decode level failed" : "");
	return r != KErrNone ? r : down;
	}

// Linux venus_runtime_resume + core_power_v4: interconnects, then the venus GDSC, then core/iface/bus clocks
static TInt PowerOn()
	{
	if (Powered)
		return KErrNone;
	TInt r = Votes(2500, 0);									// Linux's 20000 kbps keepalive
	if (r != KErrNone)
		return Fail(r, "bandwidth vote");
	if (Branch(G(EGccVideoAhb), "gcc video ahb") != KErrNone || Branch(G(EGccVideoXo), "gcc video xo") != KErrNone)
		return Fail(KErrTimedOut, "gcc clocks");
	G(EGccVideoAxi) |= 1;
	Kern::Printf("[venus] gcc: ahb %08x axi %08x xo %08x", (TUint32)G(EGccVideoAhb), (TUint32)G(EGccVideoAxi),
		(TUint32)G(EGccVideoXo));
	if ((r = GdscOn(EVenusGdsc, ECtlCore, ECtlAxi)) != KErrNone)
		return Fail(r, "venus gdsc");
	if (Rcg(KRcgXo) != KErrNone)								// source 0 = XO, divider bypassed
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
	SetLevel(0);
	VcodecPower(EFalse);
	V(ECtlAxi) &= ~1u;
	V(EAhb) &= ~1u;
	V(ECtlCore) &= ~1u;
	GdscOff(EVenusGdsc);
	Votes(0, 0);												// the keepalive minimum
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

// ---- VN3-VN4: DMA buffers in Venus's SMMU context. A buffer is a shared chunk, physically contiguous, owned by the
// kernel until op 7 (or op 4) frees it, with a handle in the caller's process; IOVAs are first-fit in the window.
struct SBuf { DChunk* iChunk; TLinAddr iKern; TUint32 iIova, iSize; TBool iCached; };
const TInt KMaxBufs = 64;
static SBuf Bufs[KMaxBufs];
static TInt Ctx = -1;											// the SMMU context (Smmu_Attach)
static DMutex* BufLock;
static NFastMutex BufLockInit;

static SBuf* Find(TUint32 aIova, TUint32 aLen)					// the buffer holding [aIova, aIova + aLen)
	{
	for (TInt i = 0; i < KMaxBufs; ++i)
		if (Bufs[i].iChunk && aIova >= Bufs[i].iIova && aIova - Bufs[i].iIova < Bufs[i].iSize
			&& aLen <= Bufs[i].iSize - (aIova - Bufs[i].iIova))
			return &Bufs[i];
	return NULL;
	}

static void FreeBuf(SBuf& aBuf)
	{
	Smmu_Unmap(Ctx, aBuf.iIova, aBuf.iSize);					// Venus can't reach it any more, then the pages go
	NKern::ThreadEnterCS();
	Kern::ChunkClose(aBuf.iChunk);								// the caller's handle keeps its mapping until closed
	NKern::ThreadLeaveCS();
	aBuf.iChunk = NULL;
	}

static TInt Alloc(TUint32 aSize, TBool aCached, TInt& aHandle, TUint32& aIova)
	{
	aSize = (aSize + 0xfff) & ~0xfffu;
	if (!aSize || aSize > KBufMax)
		return KErrArgument;
	if (Ctx < 0 && (Ctx = Smmu_Attach(KStreams, 3)) < 0)
		{
		TInt r = Ctx;
		Ctx = -1;
		return r;
		}
	SBuf* b = NULL;
	for (TInt i = 0; i < KMaxBufs && !b; ++i)
		if (!Bufs[i].iChunk)
			b = &Bufs[i];
	if (!b)
		return KErrOverflow;
	TUint32 iova = KWindow;										// first fit: past every buffer it overlaps
	for (TBool moved = ETrue; moved; )
		{
		moved = EFalse;
		for (TInt i = 0; i < KMaxBufs; ++i)
			if (Bufs[i].iChunk && iova < Bufs[i].iIova + Bufs[i].iSize && Bufs[i].iIova < iova + aSize)
				iova = Bufs[i].iIova + Bufs[i].iSize, moved = ETrue;
		if (iova + aSize > KWindowEnd || iova + aSize < iova)
			return KErrNoMemory;
		}
	TChunkCreateInfo info;
	info.iType = TChunkCreateInfo::ESharedKernelMultiple;
	info.iMaxSize = aSize;
	info.iMapAttr = aCached ? EMapAttrCachedMax : EMapAttrBufferedNC;	// the HFI queues: uncached, as Linux's WC
	info.iOwnsMemory = ETrue;
	DChunk* chunk = NULL;
	TLinAddr kern = 0;
	TUint32 attr = 0, phys = 0;
	NKern::ThreadEnterCS();
	TInt r = Kern::ChunkCreate(info, chunk, kern, attr);
	if (r == KErrNone)
		r = Kern::ChunkCommitContiguous(chunk, 0, aSize, phys);
	if (r == KErrNone)
		{
		memclr((TAny*)kern, aSize);
		if (aCached)
			Cache::SyncMemoryBeforeDmaWrite(kern, aSize);
		r = Smmu_Map(Ctx, iova, phys, aSize);
		}
	TInt h = r == KErrNone ? Kern::MakeHandleAndOpen(NULL, chunk, EOwnerProcess) : r;
	if (h < 0)
		{
		if (r == KErrNone)
			Smmu_Unmap(Ctx, iova, aSize);
		if (chunk)
			Kern::ChunkClose(chunk);
		}
	NKern::ThreadLeaveCS();
	if (h < 0)
		return h;
	b->iChunk = chunk;
	b->iKern = kern;
	b->iIova = iova;
	b->iSize = aSize;
	b->iCached = aCached;
	aHandle = h;
	aIova = iova;
	return KErrNone;
	}

// op 8's directions: 0 the CPU wrote, Venus will read; 1 Venus will write; 2 Venus wrote, the CPU will read
static TInt Sync(TUint32 aIova, TUint32 aLen, TInt aDir)
	{
	SBuf* b = Find(aIova, aLen);
	if (!b || aDir < 0 || aDir > 2)
		return KErrArgument;
	if (!b->iCached || !aLen)
		return KErrNone;
	TLinAddr a = b->iKern + (aIova - b->iIova);
	if (aDir == 0)
		Cache::SyncMemoryBeforeDmaWrite(a, aLen);
	else if (aDir == 1)
		Cache::SyncMemoryBeforeDmaRead(a, aLen);
	else
		Cache::SyncMemoryAfterDmaRead(a, aLen);
	return KErrNone;
	}

static void FreeAll()
	{
	for (TInt i = 0; i < KMaxBufs; ++i)
		if (Bufs[i].iChunk)
			FreeBuf(Bufs[i]);
	}

// ---- VN4: the interrupt. The ISR reads and clears the wrapper's status (A2H bit 2, watchdog bit 4), as Linux
// venus_isr, gathers it, and masks the line until VENUSD waits again (op 9); a DFC completes the waiting request.
static volatile TUint32 IrqBits;								// gathered since the last completion
static TUint32 Irqs, Watchdogs;
static TBool Bound;
static NFastMutex WaitLock;
static DThread* Waiter;
static TRequestStatus* WaitStatus;

static void Notify()											// thread context (the DFC, op 9)
	{
	NKern::FMWait(&WaitLock);
	DThread* t = NULL;
	TRequestStatus* st = WaitStatus;
	TUint32 bits = 0;
	if (Waiter && (bits = __e32_atomic_swp_ord32(&IrqBits, 0)) != 0)
		t = Waiter, Waiter = NULL, WaitStatus = NULL;
	TBool waiting = Waiter != NULL;								// nothing came (or nothing set): the line back on
	NKern::FMSignal(&WaitLock);
	if (waiting && Bound)
		A64_MaskSpi(KIntId, EFalse);
	if (t)
		{
		Kern::RequestComplete(t, st, (TInt)(bits & 0x7fffffff));
		NKern::ThreadEnterCS();
		t->Close(NULL);
		NKern::ThreadLeaveCS();
		}
	}

static void IrqDfcFn(TAny*) { Notify(); }
static TDfc IrqDfc(IrqDfcFn, NULL, 1);

static void Isr(TAny*)
	{
	A64_MaskSpi(KIntId, ETrue);
	if (Powered)
		{
		TUint32 s = W(EWrapperIntrStatus);
		W(EA2hSoftIntClr) = 1;
		W(EWrapperIntrClear) = s;
		__e32_atomic_ior_ord32(&IrqBits, s);
		++Irqs;
		if (s & 0x10)
			++Watchdogs;
		}
	IrqDfc.Add();
	}

// op 9 (aArm): keep the caller's request, completed with the status bits once an interrupt came (at once if one
// came since the last); op 10: complete the caller's own with KErrCancel; aThread NULL (op 4): any, with KErrAbort
static TInt Await(TBool aArm, DThread* aThread, TRequestStatus* aStatus)
	{
	if (aArm)
		{
		if (!aStatus)
			return KErrArgument;
		if (!Powered)
			return KErrNotReady;
		if (!Bound)
			{
			IrqDfc.SetDfcQ(Kern::DfcQue0());
			TInt r = A64_BindSpi(KIntId, Isr, NULL);
			if (r != KErrNone)
				return r;
			Bound = ETrue;
			}
		NKern::ThreadEnterCS();
		aThread->Open();
		NKern::ThreadLeaveCS();
		NKern::FMWait(&WaitLock);
		DThread* dead = Waiter && Waiter->iExitType != EExitPending ? Waiter : NULL;
		if (dead)
			Waiter = NULL;										// a restarted VENUSD takes over its dead one's wait
		TBool busy = Waiter != NULL;
		if (!busy)
			Waiter = aThread, WaitStatus = aStatus;
		NKern::FMSignal(&WaitLock);
		if (dead || busy)										// never both: a dead waiter makes room
			{
			NKern::ThreadEnterCS();
			(dead ? dead : aThread)->Close(NULL);
			NKern::ThreadLeaveCS();
			}
		if (busy)
			return KErrInUse;
		Notify();
		return KErrNone;
		}
	NKern::FMWait(&WaitLock);
	TBool mine = Waiter && (Waiter == aThread || !aThread);
	DThread* t = mine ? Waiter : NULL;
	TRequestStatus* s = WaitStatus;
	if (mine)
		Waiter = NULL, WaitStatus = NULL;
	NKern::FMSignal(&WaitLock);
	if (t)
		{
		Kern::RequestComplete(t, s, aThread ? KErrCancel : KErrAbort);
		NKern::ThreadEnterCS();
		t->Close(NULL);
		NKern::ThreadLeaveCS();
		}
	return KErrNone;
	}

static void Report(TDes8& aOut)									// the device list's and the monitor's detail
	{
	TInt bufs = 0;
	TUint32 bytes = 0;
	for (TInt i = 0; i < KMaxBufs; ++i)
		if (Bufs[i].iChunk)
			++bufs, bytes += Bufs[i].iSize;
	A64Device_Format(aOut, "; core %s MHz, %d buffers (%u KB), irqs %u (watchdog %u)", Level ? "100" : "19.2", bufs,
		bytes >> 10, Irqs, Watchdogs);
	TUint32 fsr = 0, fsynr = 0;
	TUint64 far = 0;
	if (Smmu_CtxFault(Ctx, fsr, far, fsynr) == KErrNone && fsr)
		A64Device_Format(aOut, "; smmu fault fsr %08x far %08x fsynr %08x", fsr, (TUint32)far, fsynr);
	}

// the monitor's "venus": the state, the wrapper's interrupt status, the firmware's control status, the buffers,
// the interrupts and the SMMU context's last fault (VN3)
void Venus_Monitor(TInt, const TPtrC8*, const TUint64*)
	{
	TBuf8<160> d;
	Report(d);
	A64Mon_Say("venus: step %d error %d ctx %d intr %08x ctrl %08x%S", Step, Error, Ctx,
		Powered ? (TUint32)W(EWrapperIntrStatus) : 0, Powered ? (TUint32)W(ECtrlStatus) : 0, &d);
	}

struct SIo { TUint32 iA, iB, iLen, iBuf; };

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
			return Fail(r, "pas begin");						// KErrInUse: TZ kept refusing beside another load
		return KErrNone;
	case 1:
		if (Step != 1 || Error)
			return KErrNotReady;
		if ((r = Pas_Segment(KPasVenus, aSegment, aOffset, aData, aLen)) != KErrNone)
			{
			Pas_Abort(KPasVenus);
			return Fail(r, "pas segment");
			}
		return KErrNone;
	case 2:
		if (Step != 1 || Error)
			return KErrNotReady;
		if ((r = Pas_End(KPasVenus)) != KErrNone)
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
			Pas_Abort(KPasVenus);
		else if (Step == 2)
			r = Pas_Shutdown(KPasVenus);
		Kern::Printf("[venus] stop: PAS shutdown (step %d) -> %d", Step, r);
		if (r != KErrNone && Step == 2)
			return Error = r;									// still running: keep it powered
		if (Bound)
			A64_MaskSpi(KIntId, ETrue);
		Await(EFalse, NULL, NULL);								// VENUSD's wait ends with KErrAbort
		FreeAll();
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

// ops 6-13 (qcom_venus.h)
static TInt Ops(TInt aOp, SIo& aIo, TAny* a1, TAny* a2)
	{
	DThread* t = &Kern::CurrentThread();
	if (aOp == 13)
		return SetLevel((TInt)aIo.iB);
	if (aOp == 9 || aOp == 10)
		return Await(aOp == 9, t, (TRequestStatus*)a2);
	if (aOp == 11 || aOp == 12)									// a register, for the HFI driver
		{
		if (!Powered)
			return KErrNotReady;
		if (aIo.iB >= KRegsSize || (aIo.iB & 3))
			return KErrArgument;
		if (aOp == 12)
			{
			W(aIo.iB) = aIo.iLen;
			return KErrNone;
			}
		aIo.iLen = W(aIo.iB);
		kumemput32(a1, &aIo, sizeof(aIo));
		return KErrNone;
		}
	if (aOp < 6 || aOp > 8)
		return KErrArgument;
	TInt r = A64Mutex_Init(BufLock, BufLockInit, _L("Venus"), KMutexOrdGeneral2);
	if (r != KErrNone)
		return r;
	NKern::ThreadEnterCS();
	Kern::MutexWait(*BufLock);
	if (aOp == 6)
		{
		TInt h = 0;
		TUint32 iova = 0;
		if ((r = Alloc(aIo.iLen, (aIo.iA >> 8) & 1, h, iova)) == KErrNone)
			{
			SIo out = { (TUint32)h, iova, (aIo.iLen + 0xfff) & ~0xfffu, 0 };
			kumemput32(a1, &out, sizeof(out));
			}
		else
			Kern::Printf("[venus] alloc %x -> %d", aIo.iLen, r);
		}
	else if (aOp == 7)
		{
		SBuf* b = Find(aIo.iB, 0);
		if (b && b->iIova == aIo.iB)
			FreeBuf(*b);
		else
			r = KErrNotFound;
		}
	else
		r = Sync(aIo.iB, aIo.iLen, aIo.iA >> 8);
	Kern::MutexSignal(*BufLock);
	NKern::ThreadLeaveCS();
	return r;
	}

TInt Venus_Hal(TAny* a1, TAny* a2)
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
	if (op >= 6)
		return Ops(op, io, a1, a2);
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
	Report(aDetail);
	if (Error)
		{
		A64Device_Format(aDetail, "; failed: %d", Error);
		return EA64DevError;
		}
	return Step == 0 ? EA64DevOff : Step == 2 ? EA64DevPartial : EA64DevStarting;	// partial: no HFI yet (VN4)
	}
A64_DEVICE("venus", "Video codec (Venus)", "qcom_venus", VenusStatus);

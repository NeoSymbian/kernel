// SPDX-License-Identifier: Apache-2.0
//
// qcom_ipa.cpp -- the SDM670's IPA v3.5.1 (DTB ipa@1e40000 "qcom,sdm670-ipa"), the packet engine between the modem
// and the AP. The modem needs it running even with no data call: on LTE data an idle IPA lets the modem's rings fill
// and it asserts (telephony C5: "IPA Assert: new_free_space > 0").
// The bring-up, in Linux's order (C5b L1): power (interconnect BCMs, the RPMh IPA clock); the GSI firmware through
// TrustZone PAS 15; an identity SMMU context for IPA's streams; ipa_config (hardware registers, SRAM canaries, hash
// config, resource groups); GSI (event rings 0/1, channels 4 AP_COMMAND_TX and 5 AP_LAN_RX, endpoints 5 and 9); the
// immediate commands that init the header/processing-context/modem SRAM and the route/filter tables; LAN_RX buffers
// and the default route; then a 1 ms poll recycles LAN_RX and answers the modem's SMP2P "ipa" clock query. The
// modem's IPA QMI handshake is HWHUB's (neohw crates/hub ipa.rs; HWHUB also calls HAL IpaStart). No IRQs: everything
// is polled. C10a: mobile data through AP_MODEM_TX/RX and HAL CellLink 0x4e2b (Ipa_CellLinkHal), and the teardown
// on a modem stop (Ipa_ModemDown, Linux ipa_modem_crashed).
// Facts (offsets, values, layouts) from Linux drivers/net/ipa: ipa_data-v3.5.1.c, reg/ipa_reg-v3.1.c,
// reg/gsi_reg-v3.5.1.c, ipa_main.c, ipa_mem.c, ipa_table.c, ipa_endpoint.c, ipa_modem.c, ipa_resource.c, gsi.c,
// gsi_trans.c, ipa_cmd.c, ipa_smp2p.c; clk-rpmh.c (IP0 = rate / (unit x 1000)) and the sdm670 interconnect data.
// shortcut: LAN_RX packets (exceptions) are counted and dropped, until something needs them.
#include <kernel/kern_priv.h>
#include <platform.h>
#include "board.h"
#include "qcom_rpmh.h"
#include "qcom_pas.h"
#include "qcom_smem.h"
#include "qcom_smmu.h"
#include "qcom_smp2p.h"
#include "qcom_ipa.h"
#include "a64_device.h"
#include "a64_mutex.h"

const TUint32 KIpa = 0x01e40000, KShared = 0x01e47000, KGsi = 0x01e04000;
const TUint32 KIpaFwPhys = 0x8c400000, KIpaFwSize = 0x10000;	// the 6T DTB's ipa-fw carve-out
const TUint32 KCoreHz = 75000000;

static TBool Powered, Loaded, Ready;
static TUint8* Fw;
static TUint32 FwLen, FwMdtLen;
static TInt Step;											// how far Ipa_Start got (the monitor's "ipa")
static TUint32 LanEvents, Queries;
// Written only by the IPA poll DFC; reset increments SMP2P's generation, without restarting healthy IPA.
static TUint32 ClockReplyGeneration = ~0u;

static volatile TUint32& R(TUint32 aOff) { return *(volatile TUint32*)A64_Io(KIpa + aOff); }
static volatile TUint32& S(TUint32 aOff) { return *(volatile TUint32*)A64_Io(KShared + aOff); }
static volatile TUint32& G(TUint32 aOff) { return *(volatile TUint32*)A64_Io(KGsi + aOff); }

// ---- DMA memory: physically contiguous, mapped non-cacheable (IPA isn't coherent with our caches)
struct SDma { TPhysAddr iPhys; TUint8* iLin; };
static TInt DmaAlloc(SDma& aDma, TUint32 aSize, TInt aAlignLog2)
	{
	NKern::ThreadEnterCS();
	TInt r = Epoc::AllocPhysicalRam(aSize, aDma.iPhys, aAlignLog2);
	DPlatChunkHw* c = NULL;
	if (r == KErrNone)
		r = DPlatChunkHw::New(c, aDma.iPhys, aSize, EMapAttrSupRw | EMapAttrBufferedNC);
	NKern::ThreadLeaveCS();
	if (r != KErrNone)
		return r;
	aDma.iLin = (TUint8*)c->LinearAddress();
	memclr(aDma.iLin, aSize);
	return KErrNone;
	}

// ---- power: the interconnects first, then the core clock (Linux ipa_power_enable)
TInt Ipa_PowerOn()
	{
	if (Powered)
		return KErrNone;
	// ipa_data-v3.5.1.c bandwidths; BCMs from the sdm670 interconnect data: IPA's own on-ramp qxm_ipa -> aggre2_noc
	// (SN10) and IMEM (SN1). Not the shared ones (SN0, SH0, MC0 = DDR, CN0): the apps RSC keeps one vote per resource
	// for the whole AP (Linux sums CPU, display, IPA...), so IPA's small numbers alone would lower DDR and the memory NoC
	// under the running CPUs. C5b: a data abort right after the SH0 vote. They are already up for the CPUs.
	// shortcut: no interconnect aggregation; IPA's DDR bandwidth rides on what the CPUs keep voted.
	struct SPath { const char* iBcm; TUint32 iAvg, iPeak, iWidth; };
	static const SPath KPaths[] = { { "SN10", 80000, 600000, 8 }, { "SN1", 0, 350000, 8 } };
	TInt r = KErrNone;
	for (TUint i = 0; i < sizeof(KPaths) / sizeof(KPaths[0]) && r == KErrNone; ++i)
		r = Bcm_Vote(KPaths[i].iBcm, KPaths[i].iAvg, KPaths[i].iPeak, KPaths[i].iWidth);
	if (r != KErrNone)
		return r;
	TUint32 addr = 0, aux[2];
	r = CmdDb_Find("IP0", addr, aux);
	if (r != KErrNone || !aux[0])
		return r != KErrNone ? r : KErrNotFound;
	TUint32 y = KCoreHz / (aux[0] * 1000);
	y = y < 1 ? 1 : y > 0x3fff ? 0x3fff : y;
	r = Rpmh_Set("IP0", 0, (1u << 30) | (1u << 29) | y);		// BCM_TCS_CMD(commit, enable, 0, rate / unit)
	Kern::Printf("[ipa] core clock: IP0 at %05x unit %d kHz -> vote %d -> %d", addr, aux[0], y, r);
	if (r == KErrNone)
		{
		Powered = ETrue;
		Kern::NanoWait(100000);
		}
	return r;
	}

TInt Ipa_SetFirmware(const TUint8* aImage, TUint32 aLen, TUint32 aMdtLen)
	{
	NKern::ThreadEnterCS();
	if (Fw)
		Kern::Free(Fw);
	Fw = (TUint8*)Kern::Alloc(aLen);
	NKern::ThreadLeaveCS();
	if (!Fw)
		return KErrNoMemory;
	memcpy(Fw, aImage, aLen);
	FwLen = aLen;
	FwMdtLen = aMdtLen;
	return KErrNone;
	}

// ---- GSI (EE 0, gsi_reg-v3.5.1.c)
enum { EChCntxt0 = 0x1c000, EChQos = 0x1c05c, EChScratch0 = 0x1c060, EEvCntxt0 = 0x1d000, EEvCntxt4 = 0x1d010,
	EEvCntxt8 = 0x1d020, EChDoorbell = 0x1e000, EEvDoorbell = 0x1e100, EGsiStatus = 0x1f000, EChCmd = 0x1f008,
	EEvCmd = 0x1f010, EHwParam2 = 0x1f040, ETypeIrqMsk = 0x1f088, ESrcChIrqMsk = 0x1f098, ESrcEvIrqMsk = 0x1f09c,
	EIeobIrqMsk = 0x1f0b8, EGlobIrqEn = 0x1f108, EGsiIrqEn = 0x1f120, EIntSet = 0x1f180, EErrorLog = 0x1f200,
	EInterEeChMsk = 0xc020, EInterEeEvMsk = 0xc024 };
static TUint32 ChReg(TInt aCh, TUint32 aOff) { return aOff + 0x80 * aCh; }
static TUint32 State(TUint32 aCntxt0) { return (aCntxt0 >> 20) & 0xf; }

static TInt WaitState(TUint32 aReg, TUint32 aState)		// Linux waits 50 ms for the command's IRQ
	{
	for (TInt i = 0; i < 500; ++i)
		{
		if (State(G(aReg)) == aState)
			return KErrNone;
		Kern::NanoWait(100000);
		}
	Kern::Printf("[ipa] gsi %05x: state %d, wanted %d", aReg, State(G(aReg)), aState);
	return KErrTimedOut;
	}

// one ring of 16-byte elements, aligned to its size; iNext = the next index software writes (TREs) or reads (events)
struct SRing { SDma iMem; TUint32 iCount, iNext; };
static TUint32 RingAddr(const SRing& aRing, TUint32 aIndex) { return aRing.iMem.iPhys + 16 * (aIndex % aRing.iCount); }

static TInt EvRingSetup(TInt aEv, SRing& aRing, TUint32 aCount)
	{
	aRing.iCount = aCount;
	aRing.iNext = 0;
	TInt r = DmaAlloc(aRing.iMem, aCount * 16, aCount == 512 ? 13 : 12);
	if (r != KErrNone)
		return r;
	if (State(G(ChReg(aEv, EEvCntxt0))) != 0)
		return KErrInUse;
	G(EEvCmd) = (0u << 24) | aEv;								// ALLOCATE
	if ((r = WaitState(ChReg(aEv, EEvCntxt0), 1)) != KErrNone)
		return r;
	G(ChReg(aEv, EEvCntxt0)) = 2 | (1u << 16) | (16u << 24);	// GPI, IRQ type, element 16 bytes
	G(ChReg(aEv, EEvCntxt0 + 4)) = aCount * 16;					// length
	G(ChReg(aEv, EEvCntxt0 + 8)) = aRing.iMem.iPhys;			// ring IOVA (identity)
	G(ChReg(aEv, EEvCntxt0 + 12)) = 0;
	G(ChReg(aEv, EEvCntxt8)) = 0x00010020;						// MODT 32 (1 ms), MODC 1
	for (TUint32 o = 0x24; o <= 0x34; o += 4)					// CNTXT_9..13: no MSI
		G(ChReg(aEv, EEvCntxt0 + o)) = 0;
	G(EEvDoorbell + 8 * aEv) = RingAddr(aRing, aCount - 1);		// "processed" up to the element before 0
	return KErrNone;
	}

static void ChannelProgram(TInt aCh, const SRing& aRing, TBool aToIpa, TInt aEv, TUint32 aQos, TUint32 aTlv);
static TInt ChannelSetup(TInt aCh, SRing& aRing, TUint32 aCount, TBool aToIpa, TInt aEv, TUint32 aQos, TUint32 aTlv)
	{
	aRing.iCount = aCount;
	aRing.iNext = 0;
	TInt r = DmaAlloc(aRing.iMem, aCount * 16, aCount == 512 ? 13 : 12);
	if (r != KErrNone)
		return r;
	if (State(G(ChReg(aCh, EChCntxt0))) != 0)
		return KErrInUse;
	G(EChCmd) = (0u << 24) | aCh;								// ALLOCATE
	if ((r = WaitState(ChReg(aCh, EChCntxt0), 1)) != KErrNone)
		return r;
	ChannelProgram(aCh, aRing, aToIpa, aEv, aQos, aTlv);
	return KErrNone;
	}

// Linux gsi_channel_program: the context, QoS and GPI scratch; at setup and again after a RESET
static void ChannelProgram(TInt aCh, const SRing& aRing, TBool aToIpa, TInt aEv, TUint32 aQos, TUint32 aTlv)
	{
	G(ChReg(aCh, EChCntxt0)) = 2 | (aToIpa ? 1u << 3 : 0) | ((TUint32)aEv << 14) | (16u << 24);
	G(ChReg(aCh, EChCntxt0 + 4)) = aRing.iCount * 16;
	G(ChReg(aCh, EChCntxt0 + 8)) = aRing.iMem.iPhys;
	G(ChReg(aCh, EChCntxt0 + 12)) = 0;
	G(ChReg(aCh, EChQos)) = aQos;
	G(ChReg(aCh, EChScratch0)) = 0;
	G(ChReg(aCh, EChScratch0 + 4)) = 0;
	G(ChReg(aCh, EChScratch0 + 8)) = (aTlv * 16) << 16;		// max outstanding TRE bytes
	TUint32 s3 = G(ChReg(aCh, EChScratch0 + 12));
	G(ChReg(aCh, EChScratch0 + 12)) = (s3 & 0xffff) | (0x20u << 16);	// outstanding threshold 2 x 16
	}

static TInt ChannelStart(TInt aCh)
	{
	G(EChCmd) = (1u << 24) | aCh;								// START
	return WaitState(ChReg(aCh, EChCntxt0), 2);
	}

// Linux gsi_channel_stop_retry: STOP, again while it is in progress; an allocated (never started) channel is stopped
static TInt ChannelStop(TInt aCh)
	{
	for (TInt i = 0; i < 10; ++i)
		{
		TUint32 s = State(G(ChReg(aCh, EChCntxt0)));
		if (s == 1 || s == 3)
			return KErrNone;
		if (s != 2 && s != 4)									// STARTED or STOP_IN_PROC
			break;
		G(EChCmd) = (2u << 24) | aCh;							// STOP, again while in progress (Linux -EAGAIN)
		for (TInt t = 0; t < 50 && State(G(ChReg(aCh, EChCntxt0))) != 3; ++t)
			Kern::NanoWait(100000);
		}
	TUint32 s = State(G(ChReg(aCh, EChCntxt0)));
	if (s == 3)
		return KErrNone;
	Kern::Printf("[ipa] gsi channel %d: state %d, would not stop", aCh, s);
	return KErrTimedOut;
	}

// Linux gsi_channel_reset: RESET a stopped (or failed) channel, twice for RX on v3.5.1 (a hardware quirk), then
// program it again; its ring starts over at index 0
static void ChannelReset(TInt aCh, SRing& aRing, TBool aToIpa, TInt aEv, TUint32 aTlv)
	{
	for (TInt n = aToIpa ? 1 : 2; n > 0; --n)
		{
		Kern::NanoWait(1000000);								// "a short delay is required before a RESET"
		TUint32 s = State(G(ChReg(aCh, EChCntxt0)));
		if (s != 3 && s != 0xf)
			continue;											// already ALLOCATED: nothing to reset
		G(EChCmd) = (9u << 24) | aCh;							// RESET
		WaitState(ChReg(aCh, EChCntxt0), 1);
		}
	aRing.iNext = 0;
	ChannelProgram(aCh, aRing, aToIpa, aEv, 0x200, aTlv);
	}

// ---- immediate commands on AP_COMMAND_TX (channel 4, event ring 0): one TRE per command, one transaction
const TInt KCmdCh = 4, KCmdEv = 0, KLanCh = 5, KLanEv = 1;
static SRing CmdRing, CmdEvRing, LanRing, LanEvRing;
static SDma Pool, Zero, Table;
struct SCmd { TUint16 iOpcode; TUint8 iPayload[24]; };

// before a doorbell: the TREs/payloads (non-cacheable RAM) must reach memory before GSI reads them. dmb ish orders
// only for the CPUs; Linux puts a dma_wmb/dsb before each doorbell
static void Dsb() { __asm__ __volatile__("dsb sy" ::: "memory"); }

static void Put64(TUint8* aP, TUint64 aV) { memcpy(aP, &aV, 8); }
static void Put32(TUint8* aP, TUint32 aV) { memcpy(aP, &aV, 4); }
static void Put16(TUint8* aP, TUint16 aV) { memcpy(aP, &aV, 2); }

// events up to the hardware's write pointer (EV_CH_E_CNTXT_4): returns how many, acknowledged through the doorbell;
// aEach sees every event (Linux struct gsi_event: xfer_ptr le64, len le16, code, type, channel)
static TUint32 EvDrain(TInt aEv, SRing& aRing, TUint32* aLastXfer = NULL, void (*aEach)(const TUint8*) = NULL)
	{
	TUint32 hw = (G(ChReg(aEv, EEvCntxt4)) - (TUint32)aRing.iMem.iPhys) / 16 % aRing.iCount;
	TUint32 n = 0;
	while (aRing.iNext % aRing.iCount != hw)
		{
		const TUint8* e = aRing.iMem.iLin + 16 * (aRing.iNext % aRing.iCount);
		if (aLastXfer)
			memcpy(aLastXfer, e, 4);							// xfer_ptr low 32 bits: the transaction's last TRE
		if (aEach)
			aEach(e);
		++aRing.iNext;
		++n;
		}
	if (n)
		G(EEvDoorbell + 8 * aEv) = RingAddr(aRing, aRing.iNext + aRing.iCount - 1);
	return n;
	}

// aType 3 = immediate commands; 4 = NOP TREs (GSI completes them without IPA: a check of GSI's TRE fetch)
static TInt Command(const SCmd* aCmds, TInt aCount, TUint32 aType = 3)
	{
	for (TInt i = 0; i < aCount; ++i)
		{
		TUint32 idx = CmdRing.iNext + i;
		TUint8* payload = Pool.iLin + 32 * (idx % 128);
		memcpy(payload, aCmds[i].iPayload, 24);
		TUint8* tre = CmdRing.iMem.iLin + 16 * (idx % CmdRing.iCount);
		Put64(tre, Pool.iPhys + 32 * (idx % 128));
		Put16(tre + 8, aCmds[i].iOpcode);
		Put16(tre + 10, 0);
		Put32(tre + 12, aType != 3 ? aType << 16 | 0x200 : i + 1 < aCount ? 0x00030001 : 0x00030600);	// IMMD_CMD + CHAIN, last: IMMD_CMD + IEOT + BEI
		}
	TUint32 first = CmdRing.iNext;
	TUint32 last = RingAddr(CmdRing, CmdRing.iNext + aCount - 1);
	CmdRing.iNext += aCount;
	TUint32 pre[8];												// ch4 RP/WP and ev0 RP/WP before the doorbell
	for (TInt i = 0; i < 4; ++i)
		{
		pre[i] = G(ChReg(KCmdCh, EChCntxt0) + 0x10 + 4 * i);
		pre[4 + i] = G(ChReg(KCmdEv, EEvCntxt4) + 4 * i);
		}
	TUint32 errBefore = G(EErrorLog);
	TUint32 db = RingAddr(CmdRing, CmdRing.iNext);					// the first unfilled TRE
	Dsb();
	G(EChDoorbell + 8 * KCmdCh) = db;
	for (TInt t = 0; t < 1000; ++t)
		{
		TUint32 xfer = 0;
		if (EvDrain(KCmdEv, CmdEvRing, &xfer) && xfer == last)
			return KErrNone;
		Kern::NanoWait(100000);
		}
	TUint32 e = G(EErrorLog);
	Kern::Printf("[ipa] command transaction (%d) timed out; GSI error log %08x (before %08x): type %d idx %d code %d "
		"args %x %x %x", aCount, e, errBefore, (e >> 24) & 0xf, (e >> 19) & 0x1f, (e >> 12) & 0xf, (e >> 8) & 0xf,
		(e >> 4) & 0xf, e & 0xf);
	TUint32 c[8];
	for (TInt i = 0; i < 8; ++i)
		c[i] = G(ChReg(KCmdCh, EChCntxt0) + 4 * i);
	Kern::Printf("[ipa] ch4 cntxt0-7 %08x %08x %08x %08x %08x %08x %08x %08x qos %08x", c[0], c[1], c[2], c[3], c[4],
		c[5], c[6], c[7], G(ChReg(KCmdCh, EChQos)));
	Kern::Printf("[ipa] ch4 scratch %08x %08x %08x %08x; before db: rp %08x %08x wp %08x %08x; db %08x",
		G(ChReg(KCmdCh, EChScratch0)), G(ChReg(KCmdCh, EChScratch0 + 4)), G(ChReg(KCmdCh, EChScratch0 + 8)),
		G(ChReg(KCmdCh, EChScratch0 + 12)), pre[0], pre[1], pre[2], pre[3], db);
	TUint32 v[4];
	for (TInt i = 0; i < 4; ++i)
		v[i] = G(ChReg(KCmdEv, EEvCntxt0) + 4 * i);
	Kern::Printf("[ipa] ev0 cntxt0-3 %08x %08x %08x %08x; 4-7 %08x %08x %08x %08x (before %08x %08x %08x %08x)", v[0],
		v[1], v[2], v[3], G(ChReg(KCmdEv, EEvCntxt4)), G(ChReg(KCmdEv, EEvCntxt4) + 4), G(ChReg(KCmdEv, EEvCntxt4) + 8),
		G(ChReg(KCmdEv, EEvCntxt4) + 12), pre[4], pre[5], pre[6], pre[7]);
	for (TInt i = 0; i < aCount; ++i)
		{
		TUint32 idx = (first + i) % CmdRing.iCount;
		const TUint32* t = (const TUint32*)(CmdRing.iMem.iLin + 16 * idx);
		const TUint32* p = (const TUint32*)(Pool.iLin + 32 * ((first + i) % 128));
		Kern::Printf("[ipa] tre %d @%08x: %08x %08x %08x %08x; payload %08x %08x %08x %08x %08x %08x", i,
			RingAddr(CmdRing, idx), t[0], t[1], t[2], t[3], p[0], p[1], p[2], p[3], p[4], p[5]);
		}
	TUint32 ep[17];
	for (TInt i = 0; i < 17; ++i)
		ep[i] = R(0x800 + 0x70 * 5 + 4 * i);
	Kern::Printf("[ipa] ep5 800-840 %x %x %x %x %x %x %x %x %x %x %x %x %x %x %x %x %x", ep[0], ep[1], ep[2], ep[3],
		ep[4], ep[5], ep[6], ep[7], ep[8], ep[9], ep[10], ep[11], ep[12], ep[13], ep[14], ep[15], ep[16]);
	for (TUint32 o = 0; o < 0x300; o += 0x40)					// IPA core, to diff with Linux's live registers
		{
		TUint32 w[16];
		for (TInt i = 0; i < 16; ++i)
			w[i] = R(o + 4 * i);
		Kern::Printf("[ipa] core %03x: %x %x %x %x %x %x %x %x %x %x %x %x %x %x %x %x", o, w[0], w[1], w[2], w[3],
			w[4], w[5], w[6], w[7], w[8], w[9], w[10], w[11], w[12], w[13], w[14], w[15]);
		}
	TUint32 fsr = 0, fsynr = 0;
	TUint64 far = 0;
	Smmu_Fault(fsr, far, fsynr);
	Kern::Printf("[ipa] smmu fsr %08x far %08x fsynr %08x; ch4 ring %08x", fsr, (TUint32)far, fsynr,
		(TUint32)CmdRing.iMem.iPhys);
	TUint32 gfsr = 0, gfsynr = 0;
	TUint64 gfar = 0;
	Smmu_GlobalFault(gfsr, gfar, gfsynr);
	Kern::Printf("[ipa] smmu global: gfsr %08x gfar %08x%08x gfsynr0 %08x", gfsr, (TUint32)(gfar >> 32), (TUint32)gfar,
		gfsynr);
	return KErrTimedOut;
	}

static SCmd TableInit(TUint16 aOp, TUint32 aSrc, TUint32 aSize, TUint32 aHash, TUint32 aNhash)
	{
	SCmd c = { aOp, { 0 } };
	TUint64 flags = (TUint64)aSize | (TUint64)aHash << 12 | (TUint64)aSize << 28 | (TUint64)aNhash << 40;
	Put64(c.iPayload, aSrc);
	Put64(c.iPayload + 8, flags);
	Put64(c.iPayload + 16, aSrc);
	return c;
	}

// REGISTER_WRITE (v3.5.1 payload: flags, offset le16, value, mask, clear options); a mask of 0 writes nothing, and
// aClearFull waits for the whole pipeline to drain first (Linux ipa_cmd_register_write_add)
static SCmd RegWrite(TUint32 aOff, TUint32 aValue, TUint32 aMask, TBool aClearFull)
	{
	SCmd c = { 0xc, { 0 } };
	Put16(c.iPayload + 2, (TUint16)aOff);
	Put32(c.iPayload + 4, aValue);
	Put32(c.iPayload + 8, aMask);
	Put32(c.iPayload + 12, aClearFull ? 2 : 0);
	return c;
	}

static SCmd DmaZero(TUint32 aSram, TUint32 aSize)
	{
	SCmd c = { 0x13, { 0 } };									// DMA_SHARED_MEM, write into IPA SRAM
	Put16(c.iPayload + 2, (TUint16)aSize);
	Put16(c.iPayload + 4, (TUint16)aSram);
	Put64(c.iPayload + 8, Zero.iPhys);
	return c;
	}

// ipa_table_setup: routes (15 x the zero rule) and filters (bitmap + 3 endpoints), unused filter tails zeroed
static TInt Tables()
	{
	SCmd tbl[8];
	tbl[0] = TableInit(0x7, Table.iPhys + 0x10, 0x78, 0x488, 0x508);
	tbl[1] = TableInit(0x8, Table.iPhys + 0x10, 0x78, 0x588, 0x608);
	tbl[2] = TableInit(0x3, Table.iPhys + 0x08, 0x20, 0x288, 0x308);
	tbl[3] = DmaZero(0x328, 0x58);
	tbl[4] = DmaZero(0x2a8, 0x58);
	tbl[5] = TableInit(0x4, Table.iPhys + 0x08, 0x20, 0x388, 0x408);
	tbl[6] = DmaZero(0x428, 0x58);
	tbl[7] = DmaZero(0x3a8, 0x58);
	return Command(tbl, 8);
	}

// ---- LAN_RX: buffers posted, recycled as their events come
const TInt KLanBufs = 32;
const TUint32 KLanBufSize = 8192;
static SDma LanBuf[KLanBufs];

static void RxPost(SRing& aRing, TPhysAddr aBuf)				// one 8 KB receive buffer (LAN_RX, AP_MODEM_RX)
	{
	TUint8* tre = aRing.iMem.iLin + 16 * (aRing.iNext % aRing.iCount);
	Put64(tre, aBuf);
	Put16(tre + 8, (TUint16)KLanBufSize);
	Put16(tre + 10, 0);
	Put32(tre + 12, 0x00020200);								// XFER + IEOT
	++aRing.iNext;
	}
static void LanPost(TInt aBuf) { RxPost(LanRing, LanBuf[aBuf].iPhys); }

static void Config()
	{
	R(0x1d0) = 0x3b;											// BCR (backward compatibility)
	R(0x74) = 0x48;												// QSB max writes
	R(0x78) = 0xc0;												// QSB max reads: what Linux writes on v3.5.1
	R(0x1f0) = 0xf0;											// COUNTER_CFG: aggregation granularity 500 us
	R(0x220) = 0x100;											// IDLE_INDICATION_CFG
	static const TUint32 KCanaries[] = { 0x280, 0x284, 0x300, 0x304, 0x380, 0x384, 0x400, 0x404, 0x480, 0x484, 0x500,
		0x504, 0x580, 0x584, 0x600, 0x604, 0x680, 0x684, 0x7c8, 0x7cc, 0x1bfc };
	for (TUint i = 0; i < sizeof(KCanaries) / sizeof(KCanaries[0]); ++i)
		S(KCanaries[i]) = 0xdeadbeef;
	R(0x300c) = 0;												// IPA_IRQ_EN: then the uC's two (polled anyway)
	R(0x300c) = 0xc;
	for (TInt n = 0; n <= 14; ++n)								// filter/route hash masks off
		R(0x85c + 0x70 * n) &= ~((0x7fu) | (0x7fu << 16));
	static const TUint32 KRsrc[][2] = { { 0x400, 0x3f013f01 }, { 0x404, 0x3f010000 }, { 0x420, 0x0a0a0a0a },
		{ 0x424, 0x08080000 }, { 0x440, 0x0e0e0c0c }, { 0x444, 0x08080000 }, { 0x460, 0x3f003f00 },
		{ 0x464, 0x3f003f00 }, { 0x480, 0x14140e0e }, { 0x484, 0x0e0e0000 }, { 0x500, 0x04040404 },
		{ 0x504, 0x00000303 }, { 0x520, 0x3f013f02 }, { 0x524, 0x00000201 } };
	for (TUint i = 0; i < sizeof(KRsrc) / sizeof(KRsrc[0]); ++i)
		R(KRsrc[i][0]) = KRsrc[i][1];
	}

static void Endpoints()
	{
	const TUint32 e5 = 0x70 * 5, e9 = 0x70 * 9;
	R(0x800 + e5) &= ~2u;										// CTRL: no delay
	R(0x808 + e5) = 0;
	R(0x80c + e5) = 0;											// NAT bypass
	R(0x810 + e5) = 0;
	R(0x814 + e5) = 0;
	R(0x820 + e5) = 0x93;										// MODE: DMA to endpoint 9
	R(0x824 + e5) = 0;
	R(0x834 + e5) = 0;
	R(0x838 + e5) = 1;											// SRC_UL_DL
	R(0x83c + e5) = 0;
	R(0x840 + e5) = 0;
	R(0x800 + e9) &= ~1u;										// CTRL: no suspend
	R(0x808 + e9) = 0;
	R(0x810 + e9) = 0;
	R(0x814 + e9) = 0x800;										// HDR_EXT: pad to 4 bytes
	R(0x818 + e9) = 0;
	R(0x824 + e9) = 0x4d1;										// AGGR: generic, 6 KB / 500 us
	R(0x82c + e9) = 0;											// no HOLB drop
	R(0x838 + e9) = 1;											// DST_UL_DL_DPL
	R(0x840 + e9) = 1;											// STATUS
	}

// ---- C10a: mobile data. AP_MODEM_TX = channel 3 -> endpoint 2 (event ring 2, 512 TREs, TLV 16) and AP_MODEM_RX =
// endpoint 10 -> channel 6 (event ring 3, 256 TREs, TLV 8), QMAP framed (ipa_data-v3.5.1.c). Every packet carries a
// 4-byte QMAP header {flags: command bit 7, pad length bits 5:0; mux id; length (big endian, padding included)}; the
// kernel adds it on the way out and splits IPA's aggregated downlink buffers, so the user side sees bare IP packets.
// Checksum offload stays off (the user side's IP stack computes checksums): no checksum header or trailer.
const TInt KTxCh = 3, KTxEv = 2, KTxEp = 2, KRxCh = 6, KRxEv = 3, KRxEp = 10, KModemRxEp = 12;
const TInt KRxBufs = 32, KTxSlots = 32, KTxSlot = 2048, KIpMax = 1500, KRxPkts = 64, KTxPkts = 32;
static SRing TxRing, TxEvRing, RxRing, RxEvRing;
static SDma RxBuf[KRxBufs], TxDma;
static TUint8 RxOf[256];										// AP_MODEM_RX ring index -> buffer
static TUint32 TxDone;											// TREs completed on channel 3 (posted = TxRing.iNext)
static DMutex* DataLock;										// the channels: op 2/3, the teardown, the poll's data part
static NFastMutex DataInit;
static TBool DataReady;											// channels allocated and programmed, endpoints set up
// under CellLock: the state and the packet queues shared with the HAL (NEONET reads and writes, MODEMD starts/stops)
static NFastMutex CellLock;
static TBool Started;
static TUint8 Mux;
static TUint32 Teardowns, RxPkts, TxPkts, RxDrops, TxDrops;
static TUint8 RxQ[KRxPkts][KIpMax], TxQ[KTxPkts][KIpMax];
static TUint16 RxQLen[KRxPkts], TxQLen[KTxPkts];
static TInt RxQHead, RxQCount, TxQHead, TxQCount;
static DThread* NotifyThread;									// the one waiting op 10 request (NEONET's)
static TRequestStatus* NotifyStatus;
static TBool NotifyDue;											// a packet was queued or the state changed

// ipa_endpoint_program for the two QMAP endpoints, register values as Linux writes them with checksum offload off
static void DataEndpoints()
	{
	const TUint32 tx = 0x70 * KTxEp, rx = 0x70 * KRxEp;
	R(0x800 + tx) &= ~2u;										// CTRL: no delay
	R(0x808 + tx) = 0;											// CFG: no checksum offload
	R(0x80c + tx) = 0;											// NAT bypass
	R(0x810 + tx) = 0x44;										// HDR: 4 bytes, metadata at offset 0 (the modem's)
	R(0x814 + tx) = 1;											// HDR_EXT: big endian
	R(0x820 + tx) = 0;											// MODE: basic
	R(0x824 + tx) = 0;											// AGGR: bypass
	R(0x834 + tx) = 0;											// DEAGGR
	R(0x838 + tx) = 1;											// SRC_UL_DL
	R(0x83c + tx) = 0x804;										// SEQ: 2 passes skip last uC; DMA parser
	R(0x840 + tx) = 1 | (KModemRxEp << 1);						// STATUS to the modem's endpoint 12
	R(0x800 + rx) &= ~1u;										// CTRL: no suspend
	R(0x808 + rx) = 0;
	R(0x810 + rx) = 0x002800c4;									// HDR: 4 bytes, mux id at 1, packet length at 2
	R(0x814 + rx) = 0xb;										// HDR_EXT: big endian, pad field, length incl. padding
	R(0x818 + rx) = 0xff000000;									// METADATA_MASK: the mux id byte (big endian 0xff)
	R(0x824 + rx) = 0x2004d1;									// AGGR: generic, 6 KB / 500 us, close on EOF
	R(0x82c + rx) = 0;											// no HOLB drop
	R(0x838 + rx) = 1;											// DST_UL_DL_DPL
	R(0x840 + rx) = 0;											// no status
	}

// at Ipa_Start: everything set up, the channels left stopped until op 2 (Linux ipa_setup, before the modem boots)
static TInt DataSetup()
	{
	TInt r = A64Mutex_Init(DataLock, DataInit, _L("IpaData"), KMutexOrdGeneral2);
	if (r == KErrNone)
		r = DmaAlloc(TxDma, KTxSlots * KTxSlot, 12);
	for (TInt i = 0; i < KRxBufs && r == KErrNone; ++i)
		r = DmaAlloc(RxBuf[i], KLanBufSize, 12);
	if (r == KErrNone && (r = EvRingSetup(KTxEv, TxEvRing, 512)) == KErrNone
		&& (r = ChannelSetup(KTxCh, TxRing, 512, ETrue, KTxEv, 0x200, 16)) == KErrNone
		&& (r = EvRingSetup(KRxEv, RxEvRing, 256)) == KErrNone)
		r = ChannelSetup(KRxCh, RxRing, 256, EFalse, KRxEv, 0x200, 8);
	if (r == KErrNone)
		{
		DataEndpoints();
		DataReady = ETrue;
		}
	return r;
	}

// complete a taken op 10 request and drop our hold on its thread
static void NotifyComplete(DThread* aThread, TRequestStatus* aStatus, TInt aReason)
	{
	Kern::RequestComplete(aThread, aStatus, aReason);
	NKern::ThreadEnterCS();
	aThread->Close(NULL);
	NKern::ThreadLeaveCS();
	}

static void Notify()											// complete the op 10 request if something is due
	{
	NKern::FMWait(&CellLock);
	DThread* t = NotifyDue ? NotifyThread : NULL;
	TRequestStatus* s = NotifyStatus;
	if (t)
		NotifyThread = NULL, NotifyStatus = NULL, NotifyDue = EFalse;
	NKern::FMSignal(&CellLock);
	if (t)
		NotifyComplete(t, s, KErrNone);
	}

// op 10 (aArm): keep the caller's request for Notify; op 11: complete the caller's own with KErrCancel
static TInt Notice(TBool aArm, DThread* aThread, TRequestStatus* aStatus)
	{
	if (aArm)
		{
		if (!aStatus)
			return KErrArgument;
		NKern::ThreadEnterCS();
		aThread->Open();
		NKern::ThreadLeaveCS();
		NKern::FMWait(&CellLock);
		DThread* dead = NotifyThread && NotifyThread->iMState == DThread::EDead ? NotifyThread : NULL;
		if (dead)
			NotifyThread = NULL;								// a restarted NEONET takes over its dead one's wait
		TBool busy = NotifyThread != NULL;
		if (!busy)
			NotifyThread = aThread, NotifyStatus = aStatus, NotifyDue |= RxQCount != 0;
		NKern::FMSignal(&CellLock);
		if (dead)
			{
			NKern::ThreadEnterCS();
			dead->Close(NULL);
			NKern::ThreadLeaveCS();
			}
		if (busy)
			{
			NKern::ThreadEnterCS();
			aThread->Close(NULL);
			NKern::ThreadLeaveCS();
			return KErrInUse;
			}
		Notify();
		return KErrNone;
		}
	NKern::FMWait(&CellLock);
	TBool mine = NotifyThread == aThread;
	TRequestStatus* s = NotifyStatus;
	if (mine)
		NotifyThread = NULL, NotifyStatus = NULL;
	NKern::FMSignal(&CellLock);
	if (mine)
		NotifyComplete(aThread, s, KErrCancel);
	return KErrNone;
	}

static void SetStarted(TBool aStarted, TInt aMux)				// the state op 1 reports; wakes op 10
	{
	NKern::FMWait(&CellLock);
	Started = aStarted;
	Mux = (TUint8)aMux;
	if (!aStarted)
		{
		RxQCount = 0;
		TxDrops += TxQCount;
		TxQCount = 0;
		}
	NotifyDue = ETrue;
	NKern::FMSignal(&CellLock);
	Notify();
	}

// one downlink buffer: QMAP frames back to back (no alignment padding between them on AP_MODEM_RX)
// shortcut: QMAP commands (flow control) are dropped unanswered; answer them if C10b's WDA ever enables them
static void Deaggregate(const TUint8* aP, TUint32 aLen)
	{
	TUint32 off = 0;
	while (off + 4 <= aLen)
		{
		const TUint8* h = aP + off;
		TUint32 len = (TUint32)h[2] << 8 | h[3], pad = h[0] & 0x3f;
		NKern::FMWait(&CellLock);
		if (!len || off + 4 + len > aLen)
			{
			++RxDrops;											// a bad frame: the rest of the buffer goes too
			NKern::FMSignal(&CellLock);
			break;
			}
		if (h[0] & 0x80)
			{}													// a QMAP command
		else if (h[1] != Mux || len <= pad || len - pad > (TUint32)KIpMax || RxQCount == KRxPkts)
			++RxDrops;
		else
			{
			TInt slot = (RxQHead + RxQCount++) % KRxPkts;
			memcpy(RxQ[slot], h + 4, len - pad);
			RxQLen[slot] = (TUint16)(len - pad);
			++RxPkts;
			NotifyDue = ETrue;
			}
		NKern::FMSignal(&CellLock);
		off += 4 + len;
		}
	}

static void RxEvent(const TUint8* aEvent)						// a filled AP_MODEM_RX buffer: split it, post it again
	{
	TUint32 xfer, len = 0;
	memcpy(&xfer, aEvent, 4);
	memcpy(&len, aEvent + 8, 2);
	TInt buf = RxOf[(xfer - (TUint32)RxRing.iMem.iPhys) / 16 % RxRing.iCount];
	if (len <= KLanBufSize)
		Deaggregate(RxBuf[buf].iLin, len);
	RxOf[RxRing.iNext % RxRing.iCount] = (TUint8)buf;
	RxPost(RxRing, RxBuf[buf].iPhys);
	}

// the poll's data part: TX completions, downlink buffers, queued uplink packets
// shortcut: uplink waits for the next 1 ms poll and nothing is interrupt driven; IRQs come with power management (C12)
static void DataPoll()
	{
	if (!DataLock)
		return;
	NKern::ThreadEnterCS();
	Kern::MutexWait(*DataLock);
	if (Started)
		{
		TxDone += EvDrain(KTxEv, TxEvRing);
		TUint32 rx = RxRing.iNext, tx = TxRing.iNext;
		Dsb();													// the events before the buffers they describe
		EvDrain(KRxEv, RxEvRing, NULL, RxEvent);
		if (RxRing.iNext != rx)
			{
			Dsb();
			G(EChDoorbell + 8 * KRxCh) = RingAddr(RxRing, RxRing.iNext);
			}
		for (;;)
			{
			TUint8* slot = TxDma.iLin + KTxSlot * (TxRing.iNext % KTxSlots);
			NKern::FMWait(&CellLock);
			TInt n = TxRing.iNext - TxDone < (TUint32)KTxSlots && TxQCount ? TxQLen[TxQHead] : 0;
			if (n)
				{
				slot[0] = 0;									// data, no padding
				slot[1] = Mux;
				slot[2] = (TUint8)(n >> 8);
				slot[3] = (TUint8)n;
				memcpy(slot + 4, TxQ[TxQHead], n);
				TxQHead = (TxQHead + 1) % KTxPkts;
				--TxQCount;
				++TxPkts;
				}
			NKern::FMSignal(&CellLock);
			if (!n)
				break;
			TUint8* tre = TxRing.iMem.iLin + 16 * (TxRing.iNext % TxRing.iCount);
			Put64(tre, TxDma.iPhys + KTxSlot * (TxRing.iNext % KTxSlots));
			Put16(tre + 8, (TUint16)(n + 4));
			Put16(tre + 10, 0);
			Put32(tre + 12, 0x00020200);						// XFER + IEOT
			++TxRing.iNext;
			}
		if (TxRing.iNext != tx)
			{
			Dsb();
			G(EChDoorbell + 8 * KTxCh) = RingAddr(TxRing, TxRing.iNext);
			}
		}
	Kern::MutexSignal(*DataLock);
	NKern::ThreadLeaveCS();
	Notify();
	}

// op 2 (DataLock held): start both channels and post the downlink buffers (Linux ipa_open)
static TInt DataStart(TInt aMux)
	{
	if (Started)
		return Mux == aMux ? KErrNone : KErrInUse;
	TInt r = ChannelStart(KTxCh);
	if (r == KErrNone)
		r = ChannelStart(KRxCh);
	if (r != KErrNone)
		return r;
	for (TInt i = 0; i < KRxBufs; ++i)
		{
		RxOf[RxRing.iNext % RxRing.iCount] = (TUint8)i;
		RxPost(RxRing, RxBuf[i].iPhys);
		}
	Dsb();
	G(EChDoorbell + 8 * KRxCh) = RingAddr(RxRing, RxRing.iNext);
	SetStarted(ETrue, aMux);
	Kern::Printf("[ipa] data started, mux id %d", aMux);
	return KErrNone;
	}

// op 3, a failed op 2 and the teardown (DataLock held): stop and reset both channels, drop what is queued. Linux only
// stops them (ipa_stop); the reset also clears the old generation's TREs, so the next start begins from a clean ring
static void DataStop()
	{
	TBool running = State(G(ChReg(KRxCh, EChCntxt0))) == 2;
	SetStarted(EFalse, 0);
	for (TInt i = 0; i < 100 && TxDone != TxRing.iNext; ++i)	// the uplink in flight, 10 ms at most (quiesce)
		{
		TxDone += EvDrain(KTxEv, TxEvRing);
		Kern::NanoWait(100000);
		}
	if (running)												// v3.5.1: no RX reset with an aggregation frame open
		{														// (ipa_endpoint_reset_rx_aggr); closed while buffers
		R(0x1ec) = 1u << KRxEp;									// are still posted, it lands in one and is dropped
		for (TInt i = 0; i < 30 && (R(0x10c) & (1u << KRxEp)); ++i)
			Kern::NanoWait(100000);
		if (R(0x10c) & (1u << KRxEp))
			Kern::Printf("[ipa] endpoint %d still aggregating at its reset", KRxEp);
		}
	ChannelStop(KTxCh);
	ChannelStop(KRxCh);
	ChannelReset(KTxCh, TxRing, ETrue, KTxEv, 16);
	ChannelReset(KRxCh, RxRing, EFalse, KRxEv, 8);
	EvDrain(KTxEv, TxEvRing);									// the old generation's events, discarded
	EvDrain(KRxEv, RxEvRing);
	TxDone = 0;
	}

static void ModemPause(TBool aOn)	// Linux ipa_endpoint_modem_pause_all: DELAY the modem's TX 3 and 6, SUSPEND its RX 12
	{
	static const TUint8 KModemTx[] = { 3, 6 };
	for (TUint i = 0; i < sizeof(KModemTx); ++i)
		{
		TUint32 o = 0x800 + 0x70 * KModemTx[i];
		R(o) = aOn ? R(o) | 2u : R(o) & ~2u;
		}
	TUint32 o = 0x800 + 0x70 * KModemRxEp;
	TBool was = R(o) & 1;
	R(o) = aOn ? R(o) | 1u : R(o) & ~1u;
	if (aOn && !was && (R(0x10c) & (1u << KModemRxEp)))		// suspended with a frame open: close it
		R(0x1ec) = 1u << KModemRxEp;
	}

// Before a modem stop (qcom_telhal.cpp's stop DFC), as Linux's ipa_modem_crashed at QCOM_SSR_BEFORE_SHUTDOWN: pause
// the modem's endpoints, its RX endpoint dropping at once (HOLB), every route and filter slot back to the zero rule,
// the hash caches flushed, its TX endpoints' status off (the exception reset) behind a full pipeline clear, unpause,
// our data channels stopped and reset, the modem's SRAM zeroed. The next modem generation re-arms with op 2.
// shortcut: the pipeline clear waits for its REGISTER_WRITE only, not Linux's tagged status packet on LAN_RX
void Ipa_ModemDown()
	{
	if (!Ready)
		return;
	NKern::ThreadEnterCS();
	if (DataLock)
		Kern::MutexWait(*DataLock);
	ModemPause(ETrue);
	const TUint32 hol = 0x70 * KModemRxEp;
	R(0x82c + hol) = 0;											// HOL_BLOCK_EN off, timer 0, on again
	R(0x830 + hol) = 0;
	R(0x82c + hol) = 1;
	TInt r = Tables();											// the AP uses none: all of them = the modem's
	SCmd c[4] = { RegWrite(0x90, 0x1111, 0x1111, EFalse), RegWrite(0x840 + 0x70 * 3, 0, ~0u, EFalse),
		RegWrite(0x840 + 0x70 * 6, 0, ~0u, EFalse), RegWrite(0, 0, 0, ETrue) };
	TInt r2 = Command(c, 4);
	ModemPause(EFalse);
	if (DataReady)
		DataStop();
	SCmd z[3] = { DmaZero(0x688, 0x140), DmaZero(0x7d0, 0x200), DmaZero(0xbd8, 0x1024) };
	TInt r3 = Command(z, 3);
	NKern::FMWait(&CellLock);
	TUint32 n = ++Teardowns;
	NKern::FMSignal(&CellLock);
	if (DataLock)
		Kern::MutexSignal(*DataLock);
	NKern::ThreadLeaveCS();
	Kern::Printf("[ipa] modem teardown %d: tables %d, exception reset %d, modem SRAM %d", n, r, r2, r3);
	}

// HAL CellLink (0x4e2b; a64_variant.cpp checks ReadDeviceData + WriteDeviceData, as WlanLink): a1 = the op.
//   1 state: a2 = TDes8* (max length >= 4; up to 24 bytes written) -> {u8 endpoints ready (IPA runs and AP_MODEM_TX/RX
//     are set up), u8 started, u8 mux id (op 2's, 0 when stopped), u8 layout version 1, le32 teardowns (modem stops
//     torn down: a change means a new modem generation, re-arm with op 2), le32 rx packets, le32 tx packets, le32 rx
//     dropped (queue full, too big, wrong mux id, bad frame), le32 tx dropped (refused as full or dropped at a stop)}
//   2 start: a2 = the mux id itself (an integer 1..254, the one MODEMD bound with WDS), not a pointer. KErrNone also
//     when already started with that id, KErrInUse with another
//   3 stop: no argument; the channels stop and reset, the queues empty
//   8 read: a2 = TDes8* -> the next downlink IP packet (IPv4 or IPv6, no QMAP header); KErrNotReady if none
//   9 write: a2 = TDesC8* = one IPv4/IPv6 packet of 20..1500 bytes; KErrNotReady unless started, KErrOverflow if
//     the queue (32) is full
//   10 wait: a2 = TRequestStatus*, completed (KErrNone) once a packet is queued or the state changes, at once if a
//     packet waits; one request at a time (KErrInUse); 11 completes the caller's op 10 request with KErrCancel
// Everything but op 1 is KErrNotReady until the endpoints are ready. MODEMD calls 1-3, NEONET 1 and 8-11.
TInt Ipa_CellLinkHal(TAny* a1, TAny* a2)
	{
	TInt op = (TInt)(TLinAddr)a1;
	DThread* t = &Kern::CurrentThread();
	if (op == 1)
		{
		TUint8 b[24];
		NKern::FMWait(&CellLock);
		b[0] = (TUint8)DataReady;
		b[1] = (TUint8)Started;
		b[2] = Mux;
		b[3] = 1;
		TUint32 w[5] = { Teardowns, RxPkts, TxPkts, RxDrops, TxDrops };
		NKern::FMSignal(&CellLock);
		memcpy(b + 4, w, sizeof(w));
		TInt max = Kern::ThreadGetDesMaxLength(t, a2);
		if (max < 4)
			return KErrArgument;
		return Kern::ThreadDesWrite(t, a2, TPtrC8(b, Min(max, (TInt)sizeof(b))), 0, KChunkShiftBy0, NULL);
		}
	if (!DataReady)
		return KErrNotReady;
	if (op == 10 || op == 11)
		return Notice(op == 10, t, (TRequestStatus*)a2);
	if (op == 2 || op == 3)
		{
		TInt mux = (TInt)(TLinAddr)a2;
		if (op == 2 && (mux < 1 || mux > 254))
			return KErrArgument;
		NKern::ThreadEnterCS();
		Kern::MutexWait(*DataLock);
		TInt r = KErrNone;
		if (op == 2 && (r = DataStart(mux)) != KErrNone && r != KErrInUse)
			DataStop();
		else if (op == 3)
			DataStop();
		Kern::MutexSignal(*DataLock);
		NKern::ThreadLeaveCS();
		return r;
		}
	if (op != 8 && op != 9)
		return KErrArgument;
	NKern::ThreadEnterCS();
	TUint8* buf = (TUint8*)Kern::Alloc(KIpMax);					// not on the caller's small supervisor stack
	NKern::ThreadLeaveCS();
	if (!buf)
		return KErrNoMemory;
	TInt r = KErrNone, n = 0;
	if (op == 8)
		{
		NKern::FMWait(&CellLock);
		if (RxQCount)
			{
			n = RxQLen[RxQHead];
			memcpy(buf, RxQ[RxQHead], n);
			RxQHead = (RxQHead + 1) % KRxPkts;
			--RxQCount;
			}
		NKern::FMSignal(&CellLock);
		r = !n ? KErrNotReady : Kern::ThreadDesWrite(t, a2, TPtrC8(buf, n), 0, KChunkShiftBy0, NULL);
		}
	else
		{
		n = a2 ? Kern::ThreadGetDesLength(t, a2) : 0;
		TPtr8 des(buf, KIpMax);
		if (n < 20 || n > KIpMax || Kern::ThreadDesRead(t, a2, des, 0, KChunkShiftBy0) != KErrNone ||
			(buf[0] >> 4 != 4 && buf[0] >> 4 != 6))
			r = KErrArgument;
		else
			{
			NKern::FMWait(&CellLock);
			if (!Started)
				r = KErrNotReady;
			else if (TxQCount == KTxPkts)
				{
				r = KErrOverflow;
				++TxDrops;
				}
			else
				{
				TInt slot = (TxQHead + TxQCount++) % KTxPkts;
				memcpy(TxQ[slot], buf, n);
				TxQLen[slot] = (TUint16)n;
				}
			NKern::FMSignal(&CellLock);
			}
		}
	NKern::ThreadEnterCS();
	Kern::Free(buf);
	NKern::ThreadLeaveCS();
	return r;
	}

// ---- the 1 ms poll: LAN_RX recycled, the modem's clock query answered
static TDynamicDfcQue* PollQ;
static void PollFn(TAny*);
static TDfc PollDfc(PollFn, NULL, 1);
static void PollTick(TAny*) { PollDfc.Add(); }
static NTimer PollTimer(PollTick, NULL);
static TUint8 LanOf[256];										// ring index -> buffer

static void PollFn(TAny*)
	{
	TUint32 before = LanRing.iNext;
	TUint32 done = LanEvRing.iNext;
	TUint32 n = EvDrain(KLanEv, LanEvRing);
	for (TUint32 i = 0; i < n; ++i)								// in order: event k completes TRE k of the ring
		{
		TInt buf = LanOf[(done + i) % LanRing.iCount];
		LanOf[LanRing.iNext % LanRing.iCount] = (TUint8)buf;
		LanPost(buf);
		}
	LanEvents += n;
	if (LanRing.iNext != before)
		{
		Dsb();
		G(EChDoorbell + 8 * KLanCh) = RingAddr(LanRing, LanRing.iNext);
		}
	DataPoll();
	// The modem's clock query: its "ipa" bit 0. After a modem restart the new boot sets it to 1 again, the value the
	// old one left, which SMP2P's stale filter hides (no answer, and the modem asserted "ipa_hwp_init ... didnt rx
	// any ind frm HWP" 2 s after every restart, 2026-11-21): read it unfiltered once this boot reported ready.
	TUint32 generation = Smp2p_Generation(KSmemHostModem), in = 0, sk = 0;
	TBool up = Smp2p_In(KSmemHostModem, "slave-kernel", sk) == KErrNone && (sk & KMssReady) && !(sk & KMssFatal);
	if (generation != ClockReplyGeneration && up && Smp2p_InRaw(KSmemHostModem, "ipa", in) == KErrNone && (in & 1))
		{
		// Enabled before valid, as Linux. Every write checks generation under SMP2P's state lock.
		// A reset between either write and this DFC's acknowledgement leaves the new generation pending.
		TInt r = Smp2p_Set(KSmemHostModem, "ipa", 2, 2, generation);
		if (r == KErrNone)
			r = Smp2p_Set(KSmemHostModem, "ipa", 1, 1, generation);
		if (r == KErrNone)
			{
			ClockReplyGeneration = generation;
			++Queries;
			Kern::Printf("[ipa] the modem asked for the IPA clock: answered on (generation %d)", generation);
			}
		}
	PollTimer.OneShot(NKern::TimerTicks(1));
	}


TInt Ipa_Start()
	{
	if (Ready)
		return KErrNone;
	if (!Fw)
		return KErrNotReady;
	Step = 1;
	TInt r = Ipa_PowerOn();
	if (r != KErrNone)
		return r;
	TUint32 shared = R(0x54);									// SHARED_MEM_SIZE: offset (bits 31:16) must be 0
	if (shared >> 16)
		return KErrNotSupported;								// every SRAM offset below assumes it
	Step = 2;
	// IPA's streams 0x720 and 0x722, one exact match each as Linux (C5b: one masked match 0x720/2 wasn't used)
	if ((r = Smmu_IdentityMap(0x720, 0)) != KErrNone || (r = Smmu_IdentityMap(0x722, 0)) != KErrNone)
		return r;
	r = Smem_Alloc(KSmemHostModem, 497, 0x2000);				// SMEM_IPA_FILTER_TABLE, for the modem
	if (r != KErrNone && r != KErrAlreadyExists)
		return r;
	Step = 3;
	Config();													// before the firmware, as Linux (ipa_config, then load)
	Step = 4;
	if (!Loaded)
		{
		r = Pas_Load(KPasIpa, Fw, FwLen, FwMdtLen, KIpaFwPhys, KIpaFwSize);
		Loaded = r == KErrNone;
		if (r != KErrNone)
			return r;
		}
	TUint32 flavor = R(0x210);
	Step = 5;
	// DMA: the zero buffer, the command payloads, the route/filter table (zero rule, filter bitmap, 15 pointers)
	if ((r = DmaAlloc(Zero, 0x2000, 12)) != KErrNone || (r = DmaAlloc(Pool, 0x1000, 12)) != KErrNone
		|| (r = DmaAlloc(Table, 0x1000, 12)) != KErrNone)
		return r;
	Put64(Table.iLin + 8, 0x98);								// filtered endpoints {2,3,6}, shifted by 1
	for (TInt i = 0; i < 15; ++i)
		Put64(Table.iLin + 0x10 + 8 * i, Table.iPhys);			// every slot -> the zero rule
	Step = 6;
	if (!(G(EGsiStatus) & 1))
		return KErrNotReady;
	G(EIntSet) = 1;
	G(ETypeIrqMsk) = 0;
	G(ESrcChIrqMsk) = 0;
	G(ESrcEvIrqMsk) = 0;
	G(EGlobIrqEn) = 0;
	G(EIeobIrqMsk) = 0;
	G(EInterEeChMsk) = 0;
	G(EInterEeEvMsk) = 0;
	G(EGsiIrqEn) = 0;
	TUint32 hw2 = G(EHwParam2);
	G(EErrorLog) = 0;
	Step = 7;
	if ((r = EvRingSetup(KCmdEv, CmdEvRing, 256)) != KErrNone
		|| (r = ChannelSetup(KCmdCh, CmdRing, 512, ETrue, KCmdEv, 0x20f, 20)) != KErrNone
		|| (r = EvRingSetup(KLanEv, LanEvRing, 256)) != KErrNone
		|| (r = ChannelSetup(KLanCh, LanRing, 256, EFalse, KLanEv, 0x200, 8)) != KErrNone)
		return r;
	Step = 8;
	Endpoints();
	if ((r = ChannelStart(KCmdCh)) != KErrNone)
		return r;
	Step = 9;
	SCmd nop = { 0, { 0 } };									// C5b: does GSI fetch our TREs at all?
	r = Command(&nop, 1, 4);
	Kern::Printf("[ipa] NOP TRE -> %d", r);
	if (r != KErrNone)
		return r;
	// ipa_mem_setup: the modem header table from zeros, the processing contexts and the modem's SRAM zeroed
	SCmd mem[4];
	mem[0].iOpcode = 0x9;										// HDR_INIT_LOCAL: 0x140 bytes at 0x688
	memclr(mem[0].iPayload, 24);
	Put64(mem[0].iPayload, Zero.iPhys);
	Put32(mem[0].iPayload + 8, 0x140 | (0x688u << 12));
	mem[1] = DmaZero(0x7d0, 0x200);
	mem[2] = DmaZero(0x9d0, 0x200);
	mem[3] = DmaZero(0xbd8, 0x1024);
	if ((r = Command(mem, 4)) != KErrNone)
		return r;
	R(0x1e8) = 0x7d0;											// LOCAL_PKT_PROC_CNTXT
	Step = 10;
	if ((r = Tables()) != KErrNone)
		return r;
	Step = 11;
	if ((r = ChannelStart(KLanCh)) != KErrNone)
		return r;
	for (TInt i = 0; i < KLanBufs && r == KErrNone; ++i)
		r = DmaAlloc(LanBuf[i], KLanBufSize, 12);
	if (r != KErrNone)
		return r;
	for (TInt i = 0; i < KLanBufs; ++i)
		{
		LanOf[LanRing.iNext % LanRing.iCount] = (TUint8)i;
		LanPost(i);
		}
	Dsb();
	G(EChDoorbell + 8 * KLanCh) = RingAddr(LanRing, LanRing.iNext);
	R(0x48) = 0x01120052;										// ROUTE: default to LAN_RX (endpoint 9)
	r = DataSetup();											// a failure leaves IPA up for the modem, no data
	Kern::Printf("[ipa] data endpoints -> %d", r);
	Step = 12;
	if (!PollQ && (r = Kern::DynamicDfcQCreate(PollQ, 25, _L8("IpaPoll"))) != KErrNone)
		return r;
	PollDfc.SetDfcQ(PollQ);
	PollTimer.OneShot(NKern::TimerTicks(1));
	Ready = ETrue;
	Kern::Printf("[ipa] running: flavor %08x, gsi hw %08x, GSI error log %08x", flavor, hw2, G(EErrorLog));
	return KErrNone;
	}

TInt Ipa_Reg(TUint32 aOffset, TUint32& aValue)
	{
	if (!Powered || aOffset >= 0x7000 || aOffset & 3)
		return KErrNotReady;
	aValue = R(aOffset);
	return KErrNone;
	}

TInt Ipa_Status(TUint32& aGsiStatus)
	{
	if (!Powered || !Loaded)
		return KErrNotReady;									// an unclocked or firmware-less GSI hangs the bus
	aGsiStatus = G(EGsiStatus);
	return KErrNone;
	}

void Ipa_Report(void (*aSay)(const char*, ...))
	{
	aSay("ipa: step %d ready %d; LAN_RX events %d, clock queries %d", Step, Ready, LanEvents, Queries);
	aSay("ipa data: ready %d started %d mux %d teardowns %d; rx %d tx %d, dropped rx %d tx %d", DataReady, Started, Mux,
		Teardowns, RxPkts, TxPkts, RxDrops, TxDrops);
	if (Loaded)
		aSay("ipa: GSI error log %08x, ch4 %08x ch5 %08x ev0 %08x ev1 %08x", G(EErrorLog), G(ChReg(4, EChCntxt0)),
			G(ChReg(5, EChCntxt0)), G(ChReg(0, EEvCntxt0)), G(ChReg(1, EEvCntxt0)));
	if (Loaded && DataReady)
		aSay("ipa: ch3 %08x ch6 %08x ev2 %08x ev3 %08x", G(ChReg(KTxCh, EChCntxt0)), G(ChReg(KRxCh, EChCntxt0)),
			G(ChReg(KTxEv, EEvCntxt0)), G(ChReg(KRxEv, EEvCntxt0)));
	TUint32 fsr = 0, fsynr = 0;
	TUint64 far = 0;
	if (Smmu_Fault(fsr, far, fsynr) == KErrNone)
		aSay("ipa: smmu fsr %08x far %08x fsynr %08x", fsr, (TUint32)far, fsynr);
	}

static TA64DevState IpaStatus(TDes8& aDetail)
	{
	if (Ready)
		{
		A64Device_Format(aDetail, "running; data %s, mux %d, rx %d tx %d; clock queries %d",
			!DataReady ? "unavailable" : Started ? "started" : "ready", Mux, RxPkts, TxPkts, Queries);
		return EA64DevPartial;							// polled
		}
	if (!Step)
		{
		A64Device_Format(aDetail, "not started (HWHUB starts it)");
		return EA64DevOff;
		}
	A64Device_Format(aDetail, "stopped at step %d of 12", Step);	// Ipa_Start runs inside one HAL call
	return EA64DevError;
	}
A64_DEVICE("ipa", "Packet engine (IPA)", "qcom_ipa", IpaStatus);

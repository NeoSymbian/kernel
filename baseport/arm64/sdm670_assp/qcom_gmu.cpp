// SPDX-License-Identifier: Apache-2.0
//
// qcom_gmu.cpp -- the Adreno 615's GMU (DTB gmu@506a000, "qcom,adreno-gmu-615.0"), docs hardware/gpu.md GX1: CX
// power (qcom_gpucc.cpp), the Adreno SMMU context for the GMU's stream 5, the GPU RSC/PDC sequences, the GMU's
// Cortex-M3 firmware into its ITCM/DTCM (the legacy "a630 family" path), its boot, GX on through the BOOT_SLUMBER OOB,
// SPTPRAC under CPU control, HFI v1 (INIT, FW_VERSION, PERF_TABLE, BW_TABLE, TEST), the start frequency, and the
// first RBBM read. Also the NeoGpu LDD's board hook (neo_gpu_hw.h): the PDD proper (qcom_adreno.cpp) comes with GX3.
// Facts (registers, values, order) from Linux drivers/gpu/drm/msm/adreno/{a6xx_gmu.c,a6xx_hfi.c,a6xx_hfi.h} and
// Mesa's MIT register files (a6xx_gmu.xml, a6xx.xml); the code is ours. Register addresses below are physical.
// Every RPMh address the GMU gets (its PDC's sleep/wake commands, the bandwidth table) comes from the command DB:
// Linux writes sdm845's as constants; both are logged.
// GX5: GX off and on again while the GMU runs (Gmu_GxOff/On: the slumber and boot OOBs), for qcom_adreno.cpp's idle
// collapse and its recovery's GX power cycle.
// GX6: DCVS. The perf table (the bin's OPPs) goes to the GMU at boot; a governor on NeoGpu_DfcQ samples the GMU's busy
// counter every 50 ms and changes level through the legacy DCVS OOB (up at once, down one level after 200 ms); a
// thermal cap from the GPU's TSENS sensors; the level again after every GX on. "gpu freq", "gpu dcvs".
// shortcut: polled (the hfi/gmu interrupts, SPI 304/305, stay masked); the GMU itself is never stopped
// or rebooted (Linux stops it, its RSC and HFI at each suspend and boots it warm again): a hung GMU needs a reboot.
#include <kernel/kern_priv.h>
#include <kernel/cache.h>
#include <platform.h>
#include "board.h"
#include "qcom_rpmh.h"
#include "qcom_smmu.h"
#include "qcom_gpucc.h"
#include "qcom_tsens.h"
#include "neo_gpu.h"
#include "neo_gpu_hw.h"
#include "qcom_adreno.h"
#include "a64_device.h"
#include "a64_dbgmon.h"

// the GMU's registers (Mesa a6xx_gmu.xml offsets x 4 from the GPU's 0x5000000)
enum {
	ESptpracPowerControl = 0x506a204, EItcm = 0x506d000, EBootSlumberOption = 0x5072fe0, EGxVoteIdx = 0x5072fe4,
	EMxVoteIdx = 0x5072fe8, EDcvsAckOption = 0x5072ff0, EDcvsPerf = 0x5072ff4, EDcvsBw = 0x5072ff8,
	EDcvsReturn = 0x5072ffc, ECoreFwVersion = 0x5074fe0, EIcacheConfig = 0x507d000, EDcacheConfig = 0x507d004,
	ESysBusConfig = 0x507d03c, ECm3Sysreset = 0x507e000, ECm3BootConfig = 0x507e004, EFwInitResult = 0x507e070,
	ECm3Cfg = 0x507e0b4, EInterFrameCtrl = 0x507e300, ESptpracStatus = 0x507e340, ERpmhCtrl = 0x507e3a0,
	ERpmhPowerState = 0x507e3b0, EPwrColCpMsg = 0x507e400, EPwrColCpResp = 0x507e404, EHfiCtrlStatus = 0x507e600,
	EHfiSfrAddr = 0x507e608, EHfiQtblInfo = 0x507e610, EHfiQtblAddr = 0x507e614, EHfiCtrlInit = 0x507e618,
	EG2hClr = 0x507e644, EG2hInfo = 0x507e648, EG2hMask = 0x507e64c, EH2gSet = 0x507e650, EGeneral7 = 0x507e730,
	EAoIntClr = 0x508ec10, EAoIntStatus = 0x508ec14, EAoIntMask = 0x508ec18, EAoFenceCtrl = 0x508ec40,
	EAhbFenceRange0 = 0x508ec44, EPwrCntEnable = 0x507e100, EGxGdscr = 0x509100c,
	EPwrCntXo0 = 0x507e110,										// GX6: POWER_COUNTER_XOCLK_0 L/H, busy XO ticks (19.2 MHz)
	EGfxPllL = 0x5090004, EGfxPllFrac = 0x5090038, EGfxRcgCfg = 0x5091020 };	// GX6: raw readback, GX on only
const TUint32 KRscc = 0x508d000;								// the GMU's RSC (GMU base + 0x23000)
enum { ERsccStatus0 = 0x10, ERsccSeqStart = 0x20, ERsccMatchLo = 0x24, ERsccMatchHi = 0x28, ERsccSlaveId = 0x2c,
	ERsccHiddenTcs = 0x34, ERsccOverrideStart = 0x400, ERsccSeqMem = 0x600 };
const TUint32 KPdc = 0x0b280000, KPdcSeq = 0x0b480000;			// the GPU PDC (AOSS) and its sequence memory
enum { EPdcEnable = 0x4500, EPdcSeqStart = 0x4520, EPdcTcs1 = 0x55c8, EPdcTcs3 = 0x5758 };	// a TCS: CONTROL, ENABLE, WAIT, cmds
const TUint32 KRbbm = 0x05000000;								// GX domain: only while GX is on
const TUint32 KQfpromBin = 0x007841a0;							// the speed-bin fuse word (bits 21..28)
const TUint32 KChipId = 0x06010500, KGmuChipId = 0x06015000;	// A615; the GMU's packing (minor, patch in nibbles)
// OOB requests (legacy bits): request in HOST2GMU, ack in GMU2HOST; clear = the ack bit into HOST2GMU
enum TOob { EOobGpu = 16, EOobBootSlumber = 22, EOobDcvs = 23 };
// GMU memory, one contiguous block in the GMU's SMMU context at Linux's IOVAs: dummy (fixed 0x60000000), then debug,
// log and the HFI queues
const TUint32 KIova = 0x60000000, KDebug = 0x1000, KLog = 0x5000, KHfi = 0x9000, KMemSize = 0xd000;
const TUint32 KGmuStream = 5;									// DTB iommus <&adreno_smmu 5>

static volatile TUint32& R(TUint32 aPhys) { return *(volatile TUint32*)A64_Io(aPhys); }
static void Barrier() { __asm__ __volatile__("dsb sy" ::: "memory"); }

static TInt Step, Error;										// 0 off, 1 powering, 2 GMU booting, 3 GX on, 4 running
static const char* ErrWhat = "";
static TBool Warm, Clocked;										// Clocked: CX + GMU clocks on, GMU/SMMU registers answer
static TUint32 InitResult, FwVersion, Rbbm[3], Bin, MaxMhz, OldCr0, Cr0, Idr0, Idr1, DcvsRet;
static TInt Ctx = -1;
static volatile TUint32* Mem;									// the GMU block, uncached
static TPhysAddr MemPhys;
static TUint32 Seq;

static TInt Fail(TInt aErr, const char* aWhat)
	{
	Error = aErr;
	ErrWhat = aWhat;
	Kern::Printf("[gmu] step %d: %s -> %d", Step, aWhat, aErr);
	return aErr;
	}

static TBool Poll(TUint32 aReg, TUint32 aMask, TUint32 aVal, TInt aMicros)	// 10-us steps
	{
	for (TInt i = 0; i <= aMicros / 10; ++i)
		{
		if ((R(aReg) & aMask) == aVal)
			return ETrue;
		Kern::NanoWait(10000);
		}
	return EFalse;
	}

// ---- the speed bin and the GPU's levels (DTB opp table, gpu.md section 6)
struct SOpp { TUint16 iMhz, iLevel; TUint8 iHw; TUint32 iPeakKBps; };	// + the gfx-mem path's peak (opp-peak-kBps)
static const SOpp KOpps[] = { { 180, 48, 0xf, 1804000 }, { 267, 64, 0xf, 4068000 }, { 355, 128, 0xf, 6220000 },
	{ 430, 192, 0xf, 7216000 }, { 504, 256, 0x2, 7216000 }, { 565, 256, 0xc, 7216000 }, { 650, 320, 0xc, 7216000 },
	{ 700, 384, 0x4, 7216000 }, { 750, 384, 0x8, 7216000 }, { 780, 416, 0x8, 7216000 } };
const TInt KMaxLevels = 16;
static TUint32 GxVote[KMaxLevels], GxKhz[KMaxLevels], GxKBps[KMaxLevels], CxVote[2];
static TInt GxLevels;

static TUint32 SpeedBinHw()										// Linux's fuse -> opp-supported-hw bit
	{
	Bin = (R(KQfpromBin) >> 21) & 0xff;
	switch (Bin)
		{
	case 105: return 2;
	case 146: return 4;
	case 163: return 8;
	case 0: case 90: return 1;
		}
	Kern::Printf("[gmu] speed bin %d unknown: the 430 MHz table", Bin);
	return 1;
	}

// a rail's level list from cmd-db (u16 each, trailing zeros dropped)
static TInt Arc(const char* aName, const TUint8*& aLvl, TInt& aCount)
	{
	TUint32 addr = 0;
	TInt len = 0;
	TInt r = CmdDb_Aux(aName, addr, aLvl, len);
	aCount = len / 2;
	while (r == KErrNone && aCount && !(aLvl[2 * aCount - 2] | aLvl[2 * aCount - 1]))
		--aCount;
	return r != KErrNone ? r : aCount ? KErrNone : KErrCorrupt;
	}

static TUint32 Lvl(const TUint8* aLvl, TInt aI) { return aLvl[2 * aI] | (aLvl[2 * aI + 1] << 8); }

static TInt Index(const TUint8* aLvl, TInt aCount, TUint32 aLevel, TBool aClamp)	// first level >= aLevel
	{
	for (TInt i = 0; i < aCount; ++i)
		if (Lvl(aLvl, i) >= aLevel)
			return i;
	return aClamp ? aCount - 1 : KErrNotFound;
	}

// a vote word: the primary rail's level << 16 | the secondary's index << 8 | the primary's index (Linux
// a6xx_gmu_rpmh_arc_votes_init); the secondary matched against the primary level actually chosen
static TInt Vote(const char* aPri, const char* aSec, TUint32 aLevel, TUint32& aVote)
	{
	const TUint8 *p, *s;
	TInt np, ns;
	TInt r = Arc(aPri, p, np);
	if (r == KErrNone)
		r = Arc(aSec, s, ns);
	TInt pi = r == KErrNone ? Index(p, np, aLevel, EFalse) : r;
	if (pi < 0)
		{
		Kern::Printf("[gmu] %s: level %d not in cmd-db (%d)", aPri, aLevel, pi);
		return pi;
		}
	aVote = Lvl(p, pi) << 16 | (TUint32)Index(s, ns, Lvl(p, pi), ETrue) << 8 | pi;
	return KErrNone;
	}

static TInt Votes()
	{
	TUint32 hw = SpeedBinHw();
	const TUint8* lvl;
	TInt n;
	const char* sec = Arc("gmxc.lvl", lvl, n) == KErrNone ? "gmxc.lvl" : "mx.lvl";
	GxLevels = 0;
	TInt r = Vote("gfx.lvl", sec, 0, GxVote[GxLevels]);			// level 0: off
	GxKhz[GxLevels] = GxKBps[GxLevels] = 0;
	++GxLevels;
	for (TUint i = 0; r == KErrNone && i < sizeof(KOpps) / sizeof(KOpps[0]); ++i)
		if (KOpps[i].iHw & hw)
			{
			r = Vote("gfx.lvl", sec, KOpps[i].iLevel, GxVote[GxLevels]);
			GxKBps[GxLevels] = KOpps[i].iPeakKBps;
			GxKhz[GxLevels++] = KOpps[i].iMhz * 1000;
			MaxMhz = KOpps[i].iMhz;
			}
	if (r == KErrNone)
		r = Vote("cx.lvl", "mx.lvl", 0, CxVote[0]);
	if (r == KErrNone)
		r = Vote("cx.lvl", "mx.lvl", 48, CxVote[1]);			// the GMU's 200 MHz: MIN_SVS
	Kern::Printf("[gmu] speed bin %d: %d GPU levels to %d MHz (%s); gx votes %08x..%08x, cx %08x %08x -> %d", Bin,
		GxLevels - 1, MaxMhz, sec, GxVote[0], GxVote[GxLevels - 1], CxVote[0], CxVote[1], r);
	return r;
	}

// ---- RPMh addresses from cmd-db, beside Linux's sdm845 constants
static TInt Addr(const char* aName, TUint32 aSdm845, TUint32& aAddr)
	{
	TUint32 aux[2];
	TInt r = CmdDb_Find(aName, aAddr, aux);
	Kern::Printf("[gmu] cmd-db %s: %05x (sdm845 %05x)%s -> %d", aName, aAddr, aSdm845,
		r == KErrNone && aAddr != aSdm845 ? " differs: cmd-db's used" : "", r);
	return r;
	}

static TUint32 ArcCx, ArcMx, ArcGfx, BcmSh0, BcmMc0, BcmAcv, BcmCn0;

static TInt Addresses()
	{
	TInt r = Addr("cx.lvl", 0x30000, ArcCx);
	if (r == KErrNone) r = Addr("mx.lvl", 0x30010, ArcMx);
	if (r == KErrNone) r = Addr("gfx.lvl", 0x30080, ArcGfx);	// A615's pdc_address_offset
	if (r != KErrNone)
		return r;
	// the bandwidth table's BCMs: one missing is left out of it (the GMU doesn't scale the bus on A615)
	if (Addr("SH0", 0x50000, BcmSh0) != KErrNone) BcmSh0 = 0;	// sdm845's DDR set: 0x50000, 0x5005c, 0x5000c
	if (Addr("MC0", 0x5005c, BcmMc0) != KErrNone) BcmMc0 = 0;
	if (Addr("ACV", 0x5000c, BcmAcv) != KErrNone) BcmAcv = 0;
	if (Addr("CN0", 0x50034, BcmCn0) != KErrNone) BcmCn0 = 0;	// sdm845's CNOC set: 0x50034, 0x5007c, 0x5004c
	return KErrNone;
	}

// ---- the GPU RSC and PDC (Linux a6xx_gmu_rpmh_init, the pre-A650 sequences)
static void Rscc(TUint32 aOff, TUint32 aVal) { R(KRscc + aOff) = aVal; }

static void PdcTcs(TUint32 aTcs, const TUint32 aAddr[3], const TUint32 aData[3])
	{
	R(KPdc + aTcs + 4) = 7;										// ENABLE_BANK: 3 commands
	R(KPdc + aTcs + 8) = 0;										// WAIT_FOR_CMPL_BANK
	R(KPdc + aTcs) = 0;											// CONTROL
	for (TInt i = 0; i < 3; ++i)
		{
		R(KPdc + aTcs + 0xc + 0x10 * i) = 0x10108;				// MSGID: write, response, 8
		R(KPdc + aTcs + 0x10 + 0x10 * i) = aAddr[i];
		R(KPdc + aTcs + 0x14 + 0x10 * i) = aData[i];
		}
	}

static void RpmhInit()
	{
	Rscc(ERsccStatus0, 1u << 24);								// SDE clock gating off
	Rscc(ERsccSlaveId, 1);
	static const TUint32 KHidden[6] = { 0, 0, 0, 0, 0, 0x80000000 };	// ADDR/DATA pairs (data of the third)
	for (TInt i = 0; i < 6; ++i)
		Rscc(ERsccHiddenTcs + 4 * i, KHidden[i]);
	Rscc(ERsccOverrideStart, 0);
	Rscc(ERsccSeqStart, 0x4520);
	Rscc(ERsccMatchLo, 0x4510);
	Rscc(ERsccMatchHi, 0x4514);
	static const TUint32 KRscSeq[5] = { 0xa7a506a0, 0xa1e6a6e7, 0xa2e081e1, 0xe9a982e2, 0x0020e8a8 };
	static const TUint32 KPdcProg[5] = { 0xfebea1e1, 0xa5a4a3a2, 0x8382a6e0, 0xbce3e284, 0x002081fc };
	for (TInt i = 0; i < 5; ++i)
		{
		Rscc(ERsccSeqMem + 4 * i, KRscSeq[i]);
		R(KPdcSeq + 4 * i) = KPdcProg[i];						// (a local KPdcSeq shadowed the address: GX3 review)
		}
	const TUint32 addr[3] = { ArcMx, ArcCx, ArcGfx };			// sdm845's 0x30010, 0x30000, 0x30080
	const TUint32 sleep[3] = { 1, 0, 0 }, wake[3] = { 2, 3, 3 };	// level indices: MX retention, CX/GFX off; awake
	PdcTcs(EPdcTcs1, addr, sleep);
	PdcTcs(EPdcTcs3, addr, wake);
	R(KPdc + EPdcSeqStart) = 0;
	R(KPdc + EPdcEnable) = 0x80000001;
	Barrier();
	}

// ---- the Adreno SMMU: what it looks like once CX is on, and set up if nobody did
static void SmmuState()
	{
	OldCr0 = Smmu_Enable(1);
	Smmu_Ids(1, Cr0, Idr0, Idr1);
	Kern::Printf("[gmu] adreno smmu: scr0 %08x -> %08x (clientpd %d usfcfg %d), idr0 %08x (%d smrs) idr1 %08x (%d banks, "
		"%d-KB pages)", OldCr0, Cr0, OldCr0 & 1, (OldCr0 >> 10) & 1, Idr0, Idr0 & 0xff, Idr1, Idr1 & 0xff,
		Idr1 >> 31 ? 64 : 4);
	}

// ---- GMU memory through the Adreno SMMU (stream 5)
static TInt GmuMemory()
	{
	SmmuState();
	NKern::ThreadEnterCS();
	TInt r = Epoc::AllocPhysicalRam(KMemSize, MemPhys);
	DPlatChunkHw* chunk = NULL;
	if (r == KErrNone && (r = DPlatChunkHw::New(chunk, MemPhys, KMemSize, EMapAttrSupRw | EMapAttrBufferedNC)) != KErrNone)
		Epoc::FreePhysicalRam(MemPhys, KMemSize);
	NKern::ThreadLeaveCS();
	if (r != KErrNone)
		return r;
	Mem = (volatile TUint32*)chunk->LinearAddress();
	for (TUint32 i = 0; i < KMemSize / 4; ++i)
		Mem[i] = 0;
	Barrier();
	if ((Ctx = Smmu_Attach(&KGmuStream, 1, 1)) < 0)
		{
		r = Ctx;
		Ctx = -1;
		return r;
		}
	return Smmu_Map(Ctx, KIova, MemPhys, KMemSize);
	}

// ---- HFI v1 (Linux a6xx_hfi.c): a table header, three queue headers, the queues at +4/+8/+12 KB, 1024 words each
static volatile TUint32* Hfi() { return Mem + KHfi / 4; }
static volatile TUint32* Qhdr(TInt aQ) { return Hfi() + 6 + 12 * aQ; }	// status iova type size msg_size dropped rxwm txwm rxreq txreq read write
static volatile TUint32* Qdata(TInt aQ) { return Hfi() + (0x1000 + 0x1000 * aQ) / 4; }
enum { EQRead = 10, EQWrite = 11 };

static void HfiInit()
	{
	volatile TUint32* t = Hfi();
	t[0] = 0;													// version
	t[1] = 24 + 3 * 48;											// size (Linux writes bytes)
	t[2] = 6;													// first queue header, in words
	t[3] = 12;													// queue header size, in words
	t[4] = t[5] = 3;											// queues, active
	static const TUint32 KIds[3] = { 0, 4, 5 };				// command; legacy response and debug ids
	for (TInt q = 0; q < 3; ++q)
		{
		volatile TUint32* h = Qhdr(q);
		const TUint32 v[12] = { 1, KIova + KHfi + 0x1000 + 0x1000 * q, 10u << 8 | KIds[q], 1024, 0, 0, 1, 1, 1, 0, 0, 0 };
		for (TInt i = 0; i < 12; ++i)
			h[i] = v[i];
		}
	Seq = 0;
	Barrier();
	}

static TInt HfiRead(TUint32* aMsg, TInt aMax)					// the next response message, its length in words (0: none)
	{
	volatile TUint32* h = Qhdr(1);
	TUint32 idx = h[EQRead];
	if (idx == h[EQWrite])
		{
		h[8] = 1;												// rx_request
		return 0;
		}
	TInt n = (Qdata(1)[idx] >> 8) & 0xff;
	if (n > aMax || !n)
		return KErrCorrupt;
	for (TInt i = 0; i < n; ++i, idx = (idx + 1) & 1023)
		aMsg[i] = Qdata(1)[idx];
	Barrier();
	h[EQRead] = idx;
	return n;
	}

static TUint32 FwReply;

// one command and its acknowledgement (F2H 126 with our sequence number); firmware errors (F2H 100) are logged
static TInt HfiSend(TUint32* aMsg, TInt aWords, TUint32 aId)
	{
	volatile TUint32* h = Qhdr(0);
	TUint32 w = h[EQWrite], rd = h[EQRead];
	if (((rd - w - 1) & 1023) < (TUint32)aWords)
		return KErrOverflow;
	TUint32 seq = ++Seq % 0xfff;
	aMsg[0] = seq << 20 | (TUint32)aWords << 8 | aId;			// type 0: a command
	for (TInt i = 0; i < aWords; ++i, w = (w + 1) & 1023)
		Qdata(0)[w] = aMsg[i];
	Barrier();
	h[EQWrite] = w;
	Barrier();
	R(EH2gSet) = 1;
	for (TInt tries = 0; tries < 8; ++tries)
		{
		if (!Poll(EG2hInfo, 1, 1, 1000000))
			{
			Kern::Printf("[gmu] hfi %d (seq %d): no reply; info %08x", aId, seq, (TUint32)R(EG2hInfo));
			return KErrTimedOut;
			}
		R(EG2hClr) = 1;
		TUint32 m[19];
		TInt n;
		while ((n = HfiRead(m, 19)) > 0)
			{
			if ((m[0] & 0xff) == 100)
				Kern::Printf("[gmu] hfi: firmware error %d", n > 1 ? m[1] : 0);
			else if ((m[0] & 0xff) == 126 && n >= 3 && ((m[1] >> 20) & 0xfff) == seq)
				{
				if (aId == 1 && n > 3)
					FwReply = m[3];
				if (m[2])
					Kern::Printf("[gmu] hfi %d: error %d", aId, m[2]);
				return m[2] ? KErrGeneral : KErrNone;
				}
			}
		if (n < 0)
			return n;
		}
	return KErrTimedOut;
	}

static TInt HfiStart()
	{
	TUint32 init[5] = { 0, 0, KIova + KDebug, 0x4000, Warm ? 0u : 1u };	// seg_id, debug buffer, boot state (1 cold)
	TInt r = HfiSend(init, 5, 0);
	TUint32 ver[2] = { 0, 1u << 28 | 1u << 19 | 1u << 17 };	// "supported 1.10"
	if (r == KErrNone)
		r = HfiSend(ver, 2, 1);
	FwVersion = FwReply;
	Kern::Printf("[gmu] hfi init, fw_version -> %d: firmware %08x", r, FwVersion);
	TUint32 perf[43];
	memclr(perf, sizeof(perf));
	perf[1] = GxLevels;
	perf[2] = 2;
	for (TInt i = 0; i < GxLevels; ++i)
		perf[3 + 2 * i] = GxVote[i], perf[4 + 2 * i] = GxKhz[i];
	perf[35] = CxVote[0], perf[36] = 0, perf[37] = CxVote[1], perf[38] = 200000;
	if (r == KErrNone)
		r = HfiSend(perf, 43, 4);
	// the "GMU doesn't scale the bus" table: one level; DDR SH0/MC0/ACV zero, CNOC CN0 zero/keepalive.
	// shortcut: CNOC is the one CN0 command of Linux's named tables, not sdm845's three constant addresses
	TUint32 bw[160];
	memclr(bw, sizeof(bw));
	bw[1] = 1;													// levels
	if (BcmCn0)
		{
		bw[2] = 1, bw[4] = 1;									// cnoc cmds, wait mask
		bw[6] = BcmCn0;											// cnoc addrs [6]
		bw[12] = 0x40000000, bw[18] = 0x60000001;				// cnoc data [2][6]: zero; keepalive
		}
	const TUint32 ddr[3] = { BcmSh0, BcmMc0, BcmAcv };
	for (TInt i = 0; i < 3; ++i)
		if (ddr[i])
			{
			bw[24 + bw[3]] = ddr[i];							// ddr addrs [8]
			bw[32 + bw[3]] = 0x40000000;						// ddr data [16][8], level 0: zero
			bw[5] |= 1u << bw[3]++;								// ddr cmds, wait mask
			}
	if (r == KErrNone)
		r = HfiSend(bw, 160, 3);
	TUint32 test[1];
	if (r == KErrNone)
		r = HfiSend(test, 1, 5);								// no more messages until the next boot
	Kern::Printf("[gmu] hfi perf (%d levels), bw, test -> %d", GxLevels, r);
	return r;
	}

// ---- out-of-band requests (legacy bits)
static TInt Oob(TOob aSet)
	{
	TInt ack = aSet + 8;
	R(EH2gSet) = 1u << aSet;
	TBool ok = Poll(EG2hInfo, 1u << ack, 1u << ack, 10000);
	R(EG2hClr) = 1u << ack;
	if (!ok)
		Kern::Printf("[gmu] oob %d: no ack, info %08x", aSet, (TUint32)R(EG2hInfo));
	return ok ? KErrNone : KErrTimedOut;
	}

static void OobClear(TOob aSet) { R(EH2gSet) = 1u << (aSet + 8); }

// ---- GX6: DCVS (Linux a6xx_gmu_set_freq, legacy): DCVS_ACK_OPTION 0, DCVS_PERF_SETTING 3 << 28 | the perf-table
// index, DCVS_BW_SETTING 0xff (the firmware decides), the DCVS OOB set and cleared, DCVS_RETURN 0 = done; then the
// CPU's gfx-mem vote for the level (A615: the GMU doesn't scale the bus)
static TInt Level, Cap, Fixed;									// perf-table indices (0 = off): now, thermal cap, "fix N"
static TBool Governor = ETrue, BwOn = ETrue;
static TInt BwErr = 1;											// 1: never voted
static TUint32 Changes, DcvsErrs, BusyPct, Throttles;

// shortcut: on by default since the GPU auto-start ("gpu dcvs bw off" to stop), though SH0/MC0 carry the whole AP's DDR
// vote, ours replaces the CPUs' (the IPA lesson, C5b) and ACV can't be expressed; fix once qcom_rpmh.cpp aggregates
// votes per client.
static void BwVote(TInt aLevel)
	{
	TInt r = Bcm_Vote("SH0", 0, GxKBps[aLevel], 16);			// the BCMs' nodes: qns_llcc 16-byte, ebi 4-byte ports
	BwErr = r == KErrNone ? Bcm_Vote("MC0", 0, GxKBps[aLevel], 4) : r;
	}

static TInt SetLevel(TInt aLevel)								// GX on; qcom_adreno.cpp's power lock held, or the boot
	{
	R(EDcvsAckOption) = 0;
	R(EDcvsPerf) = 3u << 28 | aLevel;
	R(EDcvsBw) = 0xff;
	TInt r = Oob(EOobDcvs);
	OobClear(EOobDcvs);
	DcvsRet = R(EDcvsReturn);
	if (r == KErrNone && DcvsRet)
		r = KErrGeneral;
	if (r != KErrNone)
		{
		if (++DcvsErrs <= 4)
			Kern::Printf("[gmu] dcvs level %d (%d MHz) -> %d, return %d", aLevel, GxKhz[aLevel] / 1000, r, DcvsRet);
		return r;
		}
	Changes += aLevel != Level;
	Level = aLevel;
	if (BwOn)
		BwVote(aLevel);
	return KErrNone;
	}

static TUint64 Cntvct()											// the 19.2 MHz always-on counter
	{
	TUint64 t;
	__asm__ __volatile__("mrs %0, cntvct_el0" : "=r"(t));
	return t;
	}

static TUint64 BusyTicks()										// GMU power counter 0: GPU busy, in XO ticks (hw init)
	{
	TUint32 h, l;
	do
		{
		h = R(EPwrCntXo0 + 4);
		l = R(EPwrCntXo0);
		} while (h != R(EPwrCntXo0 + 4));
	return (TUint64)h << 32 | l;
	}

// the thermal cap: the bonito DTB's gpu0-thermal and gpu1-thermal zones (TSENS controller 0, sensors 11 and 12),
// passive trip 95 C with 1 C hysteresis (the same zones); one level per check, as Linux's step_wise governor
const TInt KTripMilliC = 95000, KHystMilliC = 1000, KGpuSensor = 11;
static TInt HotMilliC(TInt aTemp[2])
	{
	TInt hot = KErrNotFound;
	for (TInt i = 0; i < 2; ++i)
		if (A64ThermalRead(0, KGpuSensor + i, aTemp[i]) == KErrNone && (hot == KErrNotFound || aTemp[i] > hot))
			hot = aTemp[i];
	return hot;
	}

static void Thermal()
	{
	TInt t[2] = { 0, 0 }, hot = HotMilliC(t), was = Cap;
	if (hot != KErrNotFound && hot >= KTripMilliC && Cap > 1)
		--Cap, ++Throttles;
	else if ((hot == KErrNotFound || hot < KTripMilliC - KHystMilliC) && Cap < GxLevels - 1)
		++Cap;
	if (Cap != was)
		Kern::Printf("[gmu] thermal: gpu %d mC: cap %d MHz", hot, GxKhz[Cap] / 1000);
	}

// the governor (busy share of the last 50 ms): up at once to the lowest level that would run the load at 70 % busy
// (the top above 90 %), down one level after 4 samples (200 ms) that want lower; thermal every 500 ms
const TInt KTickMs = 50, KUpPct = 90, KTargetPct = 70, KDownTicks = 4, KThermalTicks = 10;
static TUint64 LastBusy, LastT;
static TInt DownTicks;
static TUint32 Ticks;

static TInt GovTick(TAny*)										// qcom_adreno.cpp's power lock held, GX on, CP running
	{
	TUint64 b = BusyTicks(), t = Cntvct();
	TBool valid = LastT && t > LastT && b >= LastBusy;			// a counter reset (GX off) gives one invalid sample
	if (valid)
		BusyPct = b - LastBusy >= t - LastT ? 100 : (TUint32)((b - LastBusy) * 100 / (t - LastT));
	LastBusy = b;
	LastT = t;
	if (Ticks++ % KThermalTicks == 0)
		Thermal();
	TInt want = Fixed ? Fixed : Level;
	if (!Fixed && Governor && valid)
		{
		TUint32 need = (TUint32)((TUint64)GxKhz[Level] * BusyPct / KTargetPct);
		TInt l = 1;
		while (l < GxLevels - 1 && GxKhz[l] < need)
			++l;
		if (BusyPct >= (TUint32)KUpPct)
			l = GxLevels - 1;
		if (l < Level && ++DownTicks >= KDownTicks)
			want = Level - 1;
		if (l >= Level)
			want = l;
		if (l >= Level || want != Level)
			DownTicks = 0;
		}
	want = want > Cap ? Cap : want < 1 ? 1 : want;
	return want != Level ? SetLevel(want) : KErrNone;
	}

static void GovFn(TAny*);
static TDfc GovDfc(GovFn, NULL, 1);
static void GovTimerFn(TAny*) { GovDfc.Add(); }
static NTimer GovTimer(GovTimerFn, NULL);
static void GovFn(TAny*)
	{
	TInt r = Adreno_GxOnDo(GovTick, NULL);
	if (r == KErrNotReady)
		LastT = 0;												// GX off or no CP: a new baseline when it runs
	GovTimer.OneShot(NKern::TimerTicks(r == KErrNotReady ? 500 : KTickMs));
	}

// Linux a6xx_gmu_resume (legacy, cold) up to GX on, then hw_init's first step (OOB GPU_SET) and an RBBM read
static TInt Boot(const TNeoGpuFw& aFw)
	{
	if (!aFw.iGmu.iData || aFw.iGmu.iLen > 0x8000 || (aFw.iGmu.iLen & 3))
		return Fail(KErrArgument, "gmu firmware (<= 32 KB, whole words)");
	Step = 1;
	TInt r = Addresses();
	if (r == KErrNone)
		r = Votes();
	if (r != KErrNone)
		return Fail(r, "cmd-db");
	if ((r = GpuCc_PowerOn()) != KErrNone)
		return Fail(r, "cx power");
	Clocked = ETrue;
	if ((r = GmuMemory()) != KErrNone)
		return Fail(r, "gmu memory / adreno smmu");
	RpmhInit();
	HfiInit();
	R(EAoIntClr) = ~0u;
	R(EAoIntMask) = ~0u;										// polled: nothing to the GIC
	Warm = R(EGeneral7) == 1;
	R(EGeneral7) = 1;											// TCM retention
	Step = 2;
	if (!Warm)
		for (TUint32 i = 0; i < aFw.iGmu.iLen / 4; ++i)
			R(EItcm + 4 * i) = ((const TUint32*)aFw.iGmu.iData)[i];	// ITCM then DTCM, back to back
	R(EFwInitResult) = 0;
	R(ECm3BootConfig) = 2;
	R(EHfiQtblAddr) = KIova + KHfi;
	R(EHfiQtblInfo) = 1;
	R(EAhbFenceRange0) = 1u << 31 | 0xau << 18 | 0xa0;
	R(ECm3Cfg) = 0x4052;
	R(EHfiSfrAddr) = KGmuChipId;
	R(EPwrColCpMsg) = (KIova + KLog) | 3;						// the log, 16 KB
	R(ESysBusConfig) = 1;
	R(EIcacheConfig) = 1;
	R(EDcacheConfig) = 1;
	R(EInterFrameCtrl) = 0x9c40400;								// idle level ACTIVE: no IFPC, no SPTP collapse
	R(ERpmhCtrl) |= 0xf11;										// RPMh interface; LLC, DDR, MX, CX, GFX votes
	TUint32 ver = R(ECoreFwVersion);
	TUint32 mask = ver <= 0x20010004 ? ~0u : 0x1ff, want = ver <= 0x20010004 ? 0xbabeface : 0x100;
	R(ECm3Sysreset) = 1;
	R(EPwrColCpResp) = 0;
	R(ECm3Sysreset) = 0;
	TBool up = Poll(EFwInitResult, mask, want, 100000);
	InitResult = R(EFwInitResult);
	Kern::Printf("[gmu] %s boot (fw word %08x): init result %08x (want %08x) in ITCM %08x", Warm ? "warm" : "cold", ver,
		InitResult, want, (TUint32)R(EItcm));
	if (!up)
		return Fail(KErrTimedOut, "gmu firmware init");
	R(EBootSlumberOption) = 0;									// GX on: the top level's rail indices
	R(EGxVoteIdx) = GxVote[GxLevels - 1] & 0xff;
	R(EMxVoteIdx) = (GxVote[GxLevels - 1] >> 8) & 0xff;
	if ((r = Oob(EOobBootSlumber)) != KErrNone)
		return Fail(r, "oob boot_slumber (gx on)");
	Step = 3;
	R(ESptpracPowerControl) = 0x778000;							// SPTPRAC is the CPU's at idle level ACTIVE
	if (!Poll(ESptpracStatus, 0x38, 0x28, 1000))
		Kern::Printf("[gmu] sptprac: not on, status %08x", (TUint32)R(ESptpracStatus));	// Linux only logs it
	R(EHfiCtrlInit) = 1;
	if (!Poll(EHfiCtrlStatus, 1, 1, 10000))
		return Fail(KErrTimedOut, "hfi queues");
	if ((r = HfiStart()) != KErrNone)
		return Fail(r, "hfi v1");
	R(EG2hClr) = ~0u;
	R(EG2hMask) = ~(1u << 23);									// CM3_FAULT only, as Linux (the line stays off)
	Cap = GxLevels - 1;
	SetLevel(GxLevels - 1);										// start at the top level, as Linux
	if ((r = Oob(EOobGpu)) != KErrNone)							// keep GX on while the CPU reads it
		return Fail(r, "oob gpu_set");
	for (TInt i = 0; i < 3; ++i)
		Rbbm[i] = R(KRbbm + 4 * i);
	Step = 4;
	// GPU +0/+4/+8 answer once GX is on; a6xx has no chip id register there (Mesa a6xx.xml: nothing at 0..2), so the
	// chip id is the catalog's, as Linux's
	Kern::Printf("[gmu] gx on: dcvs return %d; gpu +0 %08x %08x %08x (gx answers; chip id %08x from the catalog); gx gdscr "
		"%08x", DcvsRet, Rbbm[0], Rbbm[1], Rbbm[2], KChipId, (TUint32)R(0x509100c));
	GovDfc.SetDfcQ(NeoGpu_DfcQ() ? NeoGpu_DfcQ() : Kern::DfcQue0());	// with the watchdog: never beside a recovery
	GovTimer.OneShot(NKern::TimerTicks(500));
	return KErrNone;
	}

// ---- GX5: GX off and on with the GMU up (legacy GMU at idle level ACTIVE: the CPU owns SPTPRAC). Linux a6xx_gmu.c:
// a6xx_gmu_notify_slumber, a6xx_gmu_gfx_rail_on, a6xx_sptprac_enable/disable.
void Gmu_SptpracOn()
	{
	R(ESptpracPowerControl) = 0x778000;
	if (!Poll(ESptpracStatus, 0x38, 0x28, 1000))
		Kern::Printf("[gmu] sptprac: not on, status %08x", (TUint32)R(ESptpracStatus));
	}

static TUint32 GxOffs, GxOns;

TInt Gmu_GxOff()												// the GPU idle, its bus drained (qcom_adreno.cpp)
	{
	if (Step != 4)
		return KErrNotReady;
	OobClear(EOobGpu);											// the CPU no longer holds GX on
	R(EPwrCntEnable) = 0;										// a counting power counter keeps the GMU busy
	R(EGxGdscr) |= 1u << 11;									// retention, then SPTPRAC off
	R(ESptpracPowerControl) = 0x778001;
	TBool sptp = Poll(ESptpracStatus, 4, 4, 10000);
	R(EBootSlumberOption) = 1;
	TInt r = Oob(EOobBootSlumber);
	OobClear(EOobBootSlumber);
	TUint32 state = R(ERpmhPowerState);
	if (r == KErrNone && state != 0xf)
		r = KErrTimedOut;										// the GMU didn't slumber
	R(EAoFenceCtrl) = 0;										// the AHB fence back in allow mode
	++GxOffs;
	Kern::Printf("[gmu] gx off %d: sptprac %s, rpmh state %x, gx gdscr %08x -> %d", GxOffs, sptp ? "off" : "NOT off",
		state, (TUint32)R(EGxGdscr), r);
	return r;
	}

TInt Gmu_GxOn()												// as Boot's step 3; qcom_adreno.cpp clears BOOT_SLUMBER
	{
	if (Step != 4)
		return KErrNotReady;
	R(EBootSlumberOption) = 0;
	R(EGxVoteIdx) = GxVote[GxLevels - 1] & 0xff;
	R(EMxVoteIdx) = (GxVote[GxLevels - 1] >> 8) & 0xff;
	TInt r = Oob(EOobBootSlumber);
	if (r == KErrNone)
		{
		Gmu_SptpracOn();
		SetLevel(Level);										// the level again (Linux a6xx_gmu_set_initial_freq)
		r = Oob(EOobGpu);										// GX held on again while the CPU uses it
		}
	++GxOns;
	Kern::Printf("[gmu] gx on %d: rpmh state %x, gx gdscr %08x -> %d", GxOns, (TUint32)R(ERpmhPowerState),
		(TUint32)R(EGxGdscr), r);
	return r;
	}

// ---- the NeoGpu LDD's hook (neo_gpu_hw.h)
TInt NeoGpuHw_Probe() { return KErrNone; }

static const TNeoGpuFw* KeptFw;								// d_gpu.cpp's images, kept for the boot: the CP's (GX3)

TInt NeoGpuHw_Start(const TNeoGpuFw& aFw)
	{
	KeptFw = &aFw;
	if (Step != 4)
		{
		if (Step)
			return Error ? Error : KErrInUse;					// shortcut: a failed boot stays failed until a reboot
		Error = 0;
		TInt r = KErrNone, x;
		XTRAP(x, XT_DEFAULT, r = Boot(aFw));					// a refused register (a hypervisor's abort) fails the boot
		if (x || r != KErrNone)
			return x ? Fail(x, "trap") : r;
		}
	// the CP at once, as the monitor's "gpu cp" (a no-op once it runs): an installed phone has no console
	TInt r = Adreno_Init(aFw, EFalse);
	if (r != KErrNone)
		Kern::Printf("[gmu] cp start -> %d (the monitor: gpu cp [secvid])", r);
	return r;
	}

TInt NeoGpuHw_Param(TUint32 aParam, TUint64& aValue)
	{
	switch (aParam)
		{
	case ENeoGpuParamGpuId:
		aValue = 615;
		return KErrNone;
	case ENeoGpuParamGmemSize:
		aValue = 512 * 1024;
		return KErrNone;
	case ENeoGpuParamChipId:
		if (Step != 4)
			return KErrNotReady;
		aValue = KChipId;										// as Linux: the catalog's (no a6xx chip id register)
		return KErrNone;
	case ENeoGpuParamMaxFreq:
		if (!MaxMhz)
			{
			TUint32 hw = SpeedBinHw();
			for (TUint i = 0; i < sizeof(KOpps) / sizeof(KOpps[0]); ++i)
				if (KOpps[i].iHw & hw)
					MaxMhz = KOpps[i].iMhz;
			}
		aValue = (TUint64)MaxMhz * 1000000;
		return KErrNone;
	case ENeoGpuParamVaStart:									// a process's GPU addresses: qcom_adreno.h's TTBR0 window
		aValue = KAdrenoVaStart;
		return KErrNone;
	case ENeoGpuParamVaSize:
		aValue = KAdrenoVaSize;
		return KErrNone;
	case ENeoGpuParamGmemBase:									// a6xx: GMEM at GPU address 0x100000
		aValue = 0x100000;
		return KErrNone;
	case ENeoGpuParamTimestamp:									// the 19.2 MHz always-on counter, as the GPU's own
		aValue = Cntvct();
		return KErrNone;
	case ENeoGpuParamCurFreq:									// GX6: the DCVS level's clock
		if (Step != 4)
			return KErrNotReady;
		aValue = (TUint64)GxKhz[Level] * 1000;
		return KErrNone;
		}
	return KErrNotSupported;
	}

// ---- the monitor's "gpu" (each line < 256 bytes)
static TBool Eq(const TPtrC8& aWord, const char* aLit)
	{
	TInt n = 0;
	while (aLit[n])
		++n;
	return aWord.Length() == n && memcompare(aWord.Ptr(), n, (const TUint8*)aLit, n) == 0;
	}

static TInt FixLevel(TAny*) { return SetLevel(Fixed > Cap ? Cap : Fixed); }
static TInt ReadClock(TAny* aOut)								// GX on only: the GX clock's PLL and RCG may sit on GX
	{
	TUint32* o = (TUint32*)aOut;
	o[0] = R(EGfxPllL);
	o[1] = R(EGfxPllFrac);
	o[2] = R(EGfxRcgCfg);
	return KErrNone;
	}

// "gpu freq", "gpu dcvs [on | off | fix N | bw on|off]"
static void DcvsMonitor(TInt aArgc, const TPtrC8* aArg, const TUint64* aNum)
	{
	if (Step != 4)
		{
		A64Mon_Say("gpu %S: the GMU is not running (GPUINIT first)", &aArg[1]);
		return;
		}
	if (Eq(aArg[1], "dcvs") && aArgc >= 3)
		{
		TInt r = KErrNone;
		if (Eq(aArg[2], "on"))
			Governor = ETrue, Fixed = 0;
		else if (Eq(aArg[2], "off"))
			Governor = EFalse, Fixed = 0;
		else if (Eq(aArg[2], "fix") && aArgc >= 4 && aNum[3] >= 1 && aNum[3] < (TUint64)GxLevels)
			{
			Fixed = (TInt)aNum[3];
			r = Adreno_GxOnDo(FixLevel, NULL);					// KErrNotReady: the next governor tick sets it
			}
		else if (Eq(aArg[2], "bw") && aArgc >= 4)
			{
			BwOn = Eq(aArg[3], "on");
			if (BwOn)
				BwVote(Level);
			}
		else
			{
			A64Mon_Say("gpu dcvs [on | off | fix N (1..%d) | bw on|off]", GxLevels - 1);
			return;
			}
		A64Mon_Say("gpu dcvs %S -> %d", &aArg[2], r);
		}
	TInt temp[2] = { 0, 0 }, hot = HotMilliC(temp);
	TUint32 clk[3] = { 0, 0, 0 };
	TInt gx = Adreno_GxOnDo(ReadClock, clk);
	A64Mon_Say("gpu freq: level %d of %d = %d MHz, busy %d%%, dcvs %s, cap %d MHz, top %d MHz (speed bin %d); %d changes, "
		"%d errors (return %d)", Level, GxLevels - 1, GxKhz[Level] / 1000, BusyPct, Fixed ? "fixed" : Governor ? "on" : "off",
		GxKhz[Cap] / 1000, MaxMhz, Bin, Changes, DcvsErrs, DcvsRet);
	A64Mon_Say("gpu freq: levels %d %d %d %d .. %d MHz; gpu temp %d %d mC (max %d, trip %d), %d throttles; bw %s (%d); "
		"gfx pll L %d frac %04x rcg %08x (%s)", GxKhz[1] / 1000, GxKhz[2] / 1000, GxKhz[3] / 1000, GxKhz[4] / 1000,
		GxKhz[GxLevels - 1] / 1000, temp[0], temp[1], hot, KTripMilliC, Throttles, BwOn ? "on" : "off", BwErr, clk[0],
		clk[1] & 0xffff, clk[2], gx == KErrNone ? "gx on" : "not read: gx off or no cp");
	}

void Gpu_Monitor(TInt aArgc, const TPtrC8* aArg, const TUint64* aNum)
	{
	if (aArgc >= 2 && (Eq(aArg[1], "freq") || Eq(aArg[1], "dcvs")))
		{
		DcvsMonitor(aArgc, aArg, aNum);
		return;
		}
	if (aArgc >= 2)
		{
		Adreno_Monitor(aArgc, aArg, aNum, KeptFw, Step == 4);	// gpu cp|selftest|hang|stress|idle (qcom_adreno.cpp)
		return;
		}
	static const char* const KSteps[] = { "off (GPUINIT starts it)", "powering", "gmu booting", "gx on, hfi", "running" };
	TBuf8<120> cc;
	GpuCc_Report(cc);
	A64Mon_Say("gpu: step %d %s, error %d %s; %S", Step, KSteps[Step >= 0 && Step <= 4 ? Step : 0], Error, ErrWhat, &cc);
	if (!Clocked || !GpuCc_CxOn())
		return;													// GMU and SMMU registers hang without CX
	A64Mon_Say("gmu: %s, init %08x, hfi status %x, fw %08x; g2h %08x ao %08x fence %x; rpmh state %x; sptprac %08x; "
		"dcvs %d", Warm ? "warm" : "cold", (TUint32)R(EFwInitResult), (TUint32)R(EHfiCtrlStatus), FwVersion,
		(TUint32)R(EG2hInfo), (TUint32)R(EAoIntStatus), (TUint32)R(EAoFenceCtrl), (TUint32)R(ERpmhPowerState),
		(TUint32)R(ESptpracStatus), DcvsRet);
	TUint32 fsr = 0, fsynr = 0;
	TUint64 far = 0;
	Smmu_CtxFault(Ctx, fsr, far, fsynr);
	TUint32 cr0, i0, i1;
	Smmu_Ids(1, cr0, i0, i1);
	A64Mon_Say("adreno smmu: scr0 %08x (was %08x) idr0 %08x idr1 %08x; gmu ctx %d fsr %08x far %08x fsynr %08x", cr0,
		OldCr0, i0, i1, Ctx, fsr, (TUint32)far, fsynr);
	A64Mon_Say("gpu: +0 %08x %08x %08x (chip id %08x: the catalog's), speed bin %d, max %d MHz, %d levels", Rbbm[0],
		Rbbm[1], Rbbm[2], KChipId, Bin, MaxMhz, GxLevels ? GxLevels - 1 : 0);
	Adreno_Status();
	}

static TA64DevState GpuStatus(TDes8& aDetail)
	{
	A64Device_Format(aDetail, "step %d", Step);
	if (Step == 4)
		A64Device_Format(aDetail, ": GX on, GMU firmware %08x, %d MHz top, cp %s", FwVersion, MaxMhz,
			Adreno_Running() ? "running" : "off");
	if (Error)
		{
		A64Device_Format(aDetail, "; failed: %s (%d)", ErrWhat, Error);
		return EA64DevError;
		}
	return Step == 0 ? EA64DevOff : Step != 4 ? EA64DevStarting : Adreno_Running() ? EA64DevOk : EA64DevPartial;
	}
A64_DEVICE("gpu", "GPU (Adreno 615)", "qcom_gmu", GpuStatus);

// SPDX-License-Identifier: Apache-2.0
//
// qcom_adreno.cpp -- the Adreno 615's command processor (docs hardware/gpu.md GX2 + GX3): once GX1 (qcom_gmu.cpp) has
// the GMU up and GX on, this file sets up the GPU's context on the Adreno SMMU (stream 0 on bank 0, the global table
// in TTBR1, one table per address space in TTBR0), loads the SQE, starts the ring, runs Linux's a6xx hw_init for A615
// (GBIF, 64-bit addressing, the a615 clock-gating table, UCHE, UBWC 2.0, the a630 CP protect table), CP_ME_INIT, the
// zap shader through TrustZone (PAS 13) and CP_SET_SECURE_MODE 0. Each submit switches TTBR0 in the ring
// (CP_SMMU_TABLE_UPDATE) or, as a fallback, from the CPU between idle points; it ends with CACHE_FLUSH_TS writing its
// fence to the memptrs page and raising the RBBM interrupt (SPI 300), whose ISR hands the retire to a DFC.
// Facts (registers, values, order, packets) from Linux drivers/gpu/drm/msm/adreno/{a6xx_gpu.c,a6xx_catalog.c,
// adreno_gpu.c}, drivers/iommu/arm/arm-smmu/arm-smmu-qcom.c and Mesa's MIT register files (a6xx.xml, a6xx_gmu.xml,
// adreno_pm4.xml); the code is ours. Register addresses below are physical (GPU base 0x5000000 + 4 x Mesa's offset);
// PM4 register numbers are Mesa's dword offsets.
// GX5: a watchdog (1 s with work pending and no retire) recovers a hang: a snapshot to the log, the SQE halted, the
// bus drained, an RBBM soft reset, the SQE reloaded from the kept firmware, hw init, CP_ME_INIT and secure mode 0 again
// (Linux a6xx_recover's facts; its GMU-wrapper reset, as the GMU stays up); if the CP won't come back, a GX power cycle
// through the GMU. Idle power collapse (GX off through the GMU's slumber OOB, on again at the next submit) is behind
// "gpu idle on".
// shortcut: one ring, no preemption; GX stays on (OOB GPU_SET held, GX1) unless "gpu idle on".
// shortcut: no LLC slice for the GPU (gpu.md step 17), its UCHE traffic goes uncached in the LLC: GX6.
// shortcut: A615 has no APRIV: the memptrs page (fences) is writable from any IB, as on Linux; only the rptr shadow is
// privileged and the ring and SQE read-only.
#include <kernel/kern_priv.h>
#include <platform.h>
#include "board.h"
#include "qcom_smmu.h"
#include "qcom_scm.h"
#include "qcom_pas.h"
#include "qcom_adreno.h"
#include "a64_dbgmon.h"
#include "a64_platform.h"

enum {
	// RBBM, CP, UCHE and the other GX blocks (Mesa a6xx.xml)
	ERbbmGbifHalt = 0x5000058, ERbbmGbifHaltAck = 0x500005c, ERbbmSwReset = 0x500010c, EVbifQos = 0x5000040,
	EHangIntCntl = 0x500007c, EIntClear = 0x50000dc,
	EIntMask = 0x50000e0, EClockCntl = 0x50002b8, EIntStatus = 0x5000804, ERbbmStatus = 0x5000840,
	ERbbmStatus3 = 0x500084c, EPerfCntl = 0x5001400, EBusyMasked = 0x500142c, ERbbmNcMode = 0x50014d0,
	ERbBase = 0x5002000, ERbCntl = 0x5002008, ERptrAddr = 0x5002010, ERptr = 0x5002018, EWptr = 0x500201c,
	ESqeCntl = 0x5002020, ECpHwFault = 0x5002084, ECpIntStatus = 0x500208c, ECpProtStatus = 0x5002090,
	ESqeBase = 0x50020c0, EProtCntl = 0x500213c, EProt0 = 0x5002140, ERoq1 = 0x5002304, ERoq2 = 0x5002308,
	EMemPool = 0x500230c, ECpPerfSel0 = 0x5002340, EIb1Base = 0x50024a0, EIb1Rem = 0x50024a8, EIb2Base = 0x50024ac,
	EIb2Rem = 0x50024b4, ECpScratch2 = 0x5002214, ECpAhbCntl = 0x5002634,
	EUcheMode = 0x5003804, EUcheWriteRangeMax = 0x5003814, EUcheWriteThru = 0x500381c, EUcheTrapBase = 0x5003824,
	EUcheGmemMin = 0x500382c, EUcheGmemMax = 0x5003834, EUcheWays = 0x500385c, EUcheFilter = 0x5003860,
	EUcheClientPf = 0x5003864, EGbifHalt = 0x500f114, EGbifHaltAck = 0x500f118, ERbNcMode = 0x5023820,
	EPcDbgEco = 0x5027800,
	ESpNcMode = 0x502b808, ETpl1NcMode = 0x502d810, ESecvidTrust = 0x503d000, ETsbBase = 0x503e000,
	ETsbSize = 0x503e008, ETsbCntl = 0x503e00c,
	// the GMU's (CX: always readable while GX1 holds CX on)
	ESptpracClk = 0x506a200, EPwrCntEnable = 0x507e100, EPwrCntSel0 = 0x507e104, EH2gSet = 0x507e650,
	ECgcMode = 0x508ec24, ECgcDelay = 0x508ec28, ECgcHyst = 0x508ec2c, ECxBusyMask = 0x508ec38,
	EAoFenceCtrl = 0x508ec40, EAhbFenceStatus = 0x508ec4c };
// the 12 *_ADDR_MODE_CNTL: CP VSC GRAS RB PC HLSQ VFD VPC UCHE SP TPL1 RBBM_SECVID_TSB
static const TUint32 KAddrMode[12] = { 0x5002108, 0x5003004, 0x5021804, 0x5023814, 0x5027804, 0x502f814, 0x5029804,
	0x5025804, 0x5003800, 0x502b804, 0x502d804, 0x503e040 };

// a615_hwcg (Linux a6xx_catalog.c), {Mesa dword offset, value}: the SP/TP/UCHE/RB/CCU/RAC/GPC/VFD/HLSQ/GMU_GX
// clock-gating registers. Per chip: the Adreno 630 (GX10) gets its own table.
struct SReg { TUint32 iOff, iVal; };
static const SReg KA615Hwcg[] = {
	{ 0x000b0, 0x02222222 }, { 0x000b4, 0x02222220 }, { 0x000b8, 0x00000080 }, { 0x000bc, 0x0000f3cf },
	{ 0x000c0, 0x02222222 }, { 0x000c1, 0x02222222 }, { 0x000c4, 0x22222222 }, { 0x000c5, 0x22222222 },
	{ 0x000c8, 0x22222222 }, { 0x000c9, 0x22222222 }, { 0x000cc, 0x00022222 }, { 0x000cd, 0x00022222 },
	{ 0x000e0, 0x77777777 }, { 0x000e1, 0x77777777 }, { 0x000e4, 0x77777777 }, { 0x000e5, 0x77777777 },
	{ 0x000e8, 0x77777777 }, { 0x000e9, 0x77777777 }, { 0x000ec, 0x00077777 }, { 0x000ed, 0x00077777 },
	{ 0x000d0, 0x11111111 }, { 0x000d1, 0x11111111 }, { 0x000d4, 0x11111111 }, { 0x000d5, 0x11111111 },
	{ 0x000d8, 0x11111111 }, { 0x000d9, 0x11111111 }, { 0x000dc, 0x00011111 }, { 0x000dd, 0x00011111 },
	{ 0x0010b, 0x22222222 }, { 0x0010c, 0x22222222 }, { 0x0010d, 0x22222222 }, { 0x0010e, 0x00222222 },
	{ 0x00110, 0x00000004 }, { 0x0010f, 0x00000002 }, { 0x000f0, 0x22222222 }, { 0x000f4, 0x00002222 },
	{ 0x000f8, 0x00002020 }, { 0x000f9, 0x00002220 }, { 0x000fa, 0x00002220 }, { 0x000fb, 0x00002220 },
	{ 0x00100, 0x00040f00 }, { 0x00101, 0x00040f00 }, { 0x00102, 0x00040f00 }, { 0x00103, 0x00040f00 },
	{ 0x00104, 0x05022022 }, { 0x00105, 0x00005555 }, { 0x00106, 0x00000011 }, { 0x00107, 0x00445044 },
	{ 0x00108, 0x04222222 }, { 0x00114, 0x00222222 }, { 0x00111, 0x00002222 }, { 0x0010a, 0x00000000 },
	{ 0x00116, 0x04104004 }, { 0x00113, 0x00000000 }, { 0x0011c, 0x00000000 }, { 0x00109, 0x00004000 },
	{ 0x00115, 0x00000200 }, { 0x00112, 0x00002222 }, { 0x00117, 0x00000002 }, { 0x0011b, 0x00002222 },
	{ 0x00118, 0x00000222 }, { 0x00119, 0x00000111 }, { 0x0011a, 0x00000555 } };
const TUint32 KA615ClockCntl = 0x8aa8aa82;

// a630_protect (Linux a6xx_catalog.c, also A615's): {first register, count} ranges; bit 31 = no read either (else
// writes only). The last entry runs to the end of the register space (CP_PROTECT_CNTL bit 3).
#define PROT_RO(r, n) (((TUint32)(n) & 0x3fff) << 18 | ((r) & 0x3ffff))
#define PROT_NO(r, n) (1u << 31 | PROT_RO(r, n))
static const TUint32 KA630Protect[32] = {
	PROT_RO(0x00000, 0x04ff), PROT_RO(0x00501, 0x0005), PROT_RO(0x0050b, 0x02f4), PROT_NO(0x0050e, 0x0000),
	PROT_NO(0x00510, 0x0000), PROT_NO(0x00534, 0x0000), PROT_NO(0x00800, 0x0082), PROT_NO(0x008a0, 0x0008),
	PROT_NO(0x008ab, 0x0024), PROT_RO(0x008de, 0x00ae), PROT_NO(0x00900, 0x004d), PROT_NO(0x0098d, 0x0272),
	PROT_NO(0x00e00, 0x0001), PROT_NO(0x00e03, 0x000c), PROT_NO(0x03c00, 0x00c3), PROT_RO(0x03cc4, 0x1fff),
	PROT_NO(0x08630, 0x01cf), PROT_NO(0x08e00, 0x0000), PROT_NO(0x08e08, 0x0000), PROT_NO(0x08e50, 0x001f),
	PROT_NO(0x09624, 0x01db), PROT_NO(0x09e70, 0x0001), PROT_NO(0x09e78, 0x0187), PROT_NO(0x0a630, 0x01cf),
	PROT_NO(0x0ae02, 0x0000), PROT_NO(0x0ae50, 0x032f), PROT_NO(0x0b604, 0x0000), PROT_NO(0x0be02, 0x0001),
	PROT_NO(0x0be20, 0x17df), PROT_NO(0x0f000, 0x0bff), PROT_RO(0x0fc00, 0x1fff), PROT_NO(0x11c00, 0x0000) };

// RBBM_INT_0 bits: CP_AHB_ERROR 1, ATB_ASYNCFIFO_OVERFLOW 6, CP_HW_ERROR 9, CP_IB2 13, CP_IB1 14, CP_RB 15,
// CP_CACHE_FLUSH_TS 20 (the retire), ATB_BUS_OVERFLOW 22, HANG_DETECT 23, UCHE_OOB_ACCESS 24, UCHE_TRAP 25
const TUint32 KIntMask = 0x3d0e242, KIntRetire = 1u << 20, KIntErrors = KIntMask & ~(KIntRetire | 7u << 13);
const TUint32 KGpuIntId = 32 + 300, KSmmuCbIntId = 32 + 364;	// DTB: the GPU, the Adreno SMMU's first context bank

// PM4 (Mesa adreno_pm4.xml)
enum { ECpNop = 0x10, ECpWaitRegMem = 0x3c, ECpMemWrite = 0x3d, ECpIndirectBuffer = 0x3f, ECpEventWrite = 0x46,
	ECpMeInit = 0x48, ECpSmmuTableUpdate = 0x53, ECpSetProtectedMode = 0x5f, ECpWhereAmI = 0x62,
	ECpSetSecureMode = 0x66 };
enum { EEvCacheFlushTs = 0x04, EEvCcuInvalidateDepth = 0x18, EEvCcuInvalidateColor = 0x19, EEvCacheInvalidate = 0x31 };
enum { ERegScratch2 = 0x885, ERegSramInitCmd = 0x50e, ERegSramInitStatus = 0x50f };	// dword offsets

// The global block: one contiguous allocation, uncached for the CPU, in the GPU's TTBR1 table. The GPU sees the TTBR1
// half at bit 48 (49-bit addresses, sign-extended by the SMMU: IDR2.UBS 5); Linux's kernel VM starts there too.
const TUint64 KGlobal = 1ull << 48;
const TUint32 KGlobalIova = 0x01000000;						// 16 MB up, as Linux's max(16 MB, aperture)
const TUint32 KRing = 0x0000, KRingSize = 0x8000, KMemptrs = 0x8000, KShadow = 0x9000, KIbs = 0xa000, KSqe = 0x10000,
	KBlkSize = 0x20000;
enum { EMemFence = 0, EMemTtbr0 = 2, EMemTtbr0Seq = 4, EMemHang = 8, EMemCheck = 9, EMemLoad = 10 };	// memptrs words (8+: tests)
const TUint32 KRingDw = KRingSize / 4;
const TInt KSmmuUnit = 1, KGpuCb = 0;						// the Adreno SMMU; bank 0, which CP_SMMU_TABLE_UPDATE names
const TUint32 KZapPas = 13, KZapPhys = 0x97a15000, KZapSize = 0x2000;	// DTB gpu@97a15000 (no-map)

static volatile TUint32& R(TUint32 aPhys) { return *(volatile TUint32*)A64_Io(aPhys); }
static void W64(TUint32 aPhys, TUint64 aVal) { R(aPhys) = (TUint32)aVal; R(aPhys + 4) = (TUint32)(aVal >> 32); }
static void Barrier() { __asm__ __volatile__("dsb sy" ::: "memory"); }
static TUint64 G(TUint32 aOff) { return KGlobal + KGlobalIova + aOff; }	// a global block offset's GPU address

struct SAdrenoAs { SSmmuPt* iPt; TUint32 iLastFence; };

enum TCpState { ECpOff, ECpStarting, ECpZapRefused, ECpRunning, ECpFailed, ECpRecovering, ECpSlumber };
static TCpState Cp;
static const char* CpWhat = "";
static TInt CpErr, ZapErr = 1, ApertureAvail = -99, ApertureErr = 1;	// 1: not tried
static TBool ZapLoaded, CpuSwitch, Bound, Attached, Secvid;	// Attached: bank 0 is the GPU's
static volatile TBool GxOff;								// GX collapsed (or being): no GX register reads
static const TNeoGpuFw* Fw;									// d_gpu.cpp's images, kept for the boot
static TUint32 SqeVersion;
static volatile TUint32* Blk;
static TPhysAddr BlkPhys;
static SSmmuPt* GlobalPt;
static SSmmuPt* NullPt;										// TTBR0 between address spaces: nothing mapped
static SAdrenoAs* CurAs;
static TUint32 Wptr, Seqno, LastFence, FenceDrops;
static volatile TUint32 RetiredFence;
static NFastMutex RingLock;

static volatile TUint32* Ring() { return Blk + KRing / 4; }
static volatile TUint32* Mem() { return Blk + KMemptrs / 4; }
static volatile TUint32* Ibs() { return Blk + KIbs / 4; }

static TInt Fail(TCpState aState, TInt aErr, const char* aWhat)
	{
	Cp = aState;
	CpErr = aErr;
	CpWhat = aWhat;
	Kern::Printf("[adreno] %s -> %d", aWhat, aErr);
	return aErr;
	}

static TBool After(TUint32 aA, TUint32 aB) { return (TInt)(aA - aB) >= 0; }	// fence aA at or past aB
TBool Adreno_Retired(TUint32 aFence) { return After(RetiredFence, aFence); }
TBool Adreno_Running() { return Cp == ECpRunning || Cp == ECpRecovering || Cp == ECpSlumber; }

// ---- interrupts: the RBBM (retire, errors) and the GPU's SMMU context bank (faults), both to one DFC
static volatile TUint32 IrqBits, Irqs, ErrIrqs, CpIntStatus, CpHwFault, CpProtStatus;
static volatile TUint32 Faults, FaultFsr, FaultFsynr, FaultSid, FaultFence;
static volatile TUint64 FaultFar;
static TUint32 Printed;
static void (*Hook)(TAny*);
static TAny* HookPtr;

// GX5: the watchdog (NeoGpu_DfcQ, every 100 ms while work is pending or idle collapse waits) and its counters
const TInt KWatchMs = 100, KHangMs = 1000;
static void WatchFn(TAny*);
static TDfc WatchDfc(WatchFn, NULL, 1);
static void WatchTimerFn(TAny*) { WatchDfc.Add(); }
static NTimer WatchTimer(WatchTimerFn, NULL);
static TBool Watching;										// under RingLock: the timer runs
static TUint32 WatchFence, WatchTick, IdleTick, IdleMs;		// IdleMs 0: no idle collapse (the default)
static DMutex* PwrLock;										// recovery, slumber and wake: the watchdog vs the monitor
static volatile TUint32 Hangs, HungFence, RecoverMs, Slumbers, Wakes, WakeMs;
static TUint32 Ms(TUint32 aTicks) { return (TUint32)((TUint64)aTicks * NKern::TickPeriod() / 1000); }
static void ArmLocked()											// RingLock held
	{
	if (Watching)
		return;
	Watching = ETrue;
	WatchFence = RetiredFence;
	WatchTick = IdleTick = NKern::TickCount();
	WatchTimer.OneShot(NKern::TimerTicks(KWatchMs));
	}

void Adreno_SetRetireHook(void (*aFn)(TAny*), TAny* aPtr)
	{
	HookPtr = aPtr;
	Hook = aFn;
	}

static void DfcFn(TAny*)
	{
	TUint32 f = Mem()[EMemFence];
	if (After(f, RetiredFence) && f != RetiredFence)
		RetiredFence = f;
	TUint32 bits = __e32_atomic_swp_ord32(&IrqBits, 0);
	if ((bits & KIntErrors) && Printed < 16)
		{
		++Printed;
		Kern::Printf("[adreno] irq %08x: cp int %08x hw fault %08x protect %08x; rbbm status %08x ib1 %08x rem %d",
			bits, CpIntStatus, CpHwFault, CpProtStatus, (TUint32)R(ERbbmStatus), (TUint32)R(EIb1Base),
			(TUint32)R(EIb1Rem));
		}
	static TUint32 seenFaults;
	if (Faults != seenFaults && Printed < 16)
		{
		++Printed;
		seenFaults = Faults;
		Kern::Printf("[adreno] smmu fault %d: fsr %08x far %x%08x fsynr0 %08x sid %x", Faults, FaultFsr,
			(TUint32)(FaultFar >> 32), (TUint32)FaultFar, FaultFsynr, FaultSid);
		}
	if (Hook)
		Hook(HookPtr);
	}

static TDfc Dfc(DfcFn, NULL, 1);

static void AhbOpen()
	{
	for (TInt i = 0; i < 1000 && R(EAoFenceCtrl); ++i)
		{}														// Linux: the AHB fence open (100 us) before RBBM reads
	}

static void GpuIsr(TAny*)
	{
	if (GxOff)
		return;													// masked before the collapse; nothing of GX to read
	AhbOpen();
	TUint32 s = R(EIntStatus);
	R(EIntClear) = s;
	++Irqs;
	if (s & KIntErrors)
		{
		if (s & (1u << 9))										// CP_HW_ERROR
			{
			CpIntStatus = R(ECpIntStatus);
			CpHwFault = R(ECpHwFault);
			CpProtStatus = R(ECpProtStatus);
			}
		if (++ErrIrqs > 64)
			R(EIntMask) = KIntRetire;							// an error storm: keep only the retire
		}
	__e32_atomic_ior_ord32(&IrqBits, s);
	Dfc.Add();
	}

static void SmmuIsr(TAny*)
	{
	TUint64 far;
	TUint32 fsynr, sid;
	TUint32 fsr = Smmu_BankFault(KSmmuUnit, KGpuCb, far, fsynr, sid);
	if (!fsr)
		return;
	FaultFsr = fsr;
	FaultFar = far;
	FaultFsynr = fsynr;
	FaultSid = sid;
	if (!GxOff)
		AhbOpen();
	// shortcut: the fault goes to the IB after the last one the CP finished (scratch 2, written after each IB); a
	// posted write can fault after the CP moved on. Linux only counts faults per context.
	FaultFence = GxOff ? RetiredFence + 1 : R(ECpScratch2) + 1;
	++Faults;
	Dfc.Add();
	}

// ---- the ring
static TUint32 Parity(TUint32 aV)							// PM4's odd-parity bit: 1 when aV has an even number of ones
	{
	aV ^= aV >> 16;
	aV ^= aV >> 8;
	aV ^= aV >> 4;
	return (0x9669 >> (aV & 0xf)) & 1;
	}
static void Out(TUint32 aV)
	{
	Ring()[Wptr] = aV;
	Wptr = (Wptr + 1) & (KRingDw - 1);
	}
static TUint32 Type7(TUint32 aOp, TUint32 aCount)
	{
	return 0x70000000 | aCount | Parity(aCount) << 15 | aOp << 16 | Parity(aOp) << 23;
	}
static void Pkt7(TUint32 aOp, TUint32 aCount) { Out(Type7(aOp, aCount)); }
static void Pkt4(TUint32 aReg, TUint32 aCount)
	{
	Out(0x40000000 | aCount | Parity(aCount) << 7 | aReg << 8 | Parity(aReg) << 27);
	}
static void Out64(TUint64 aV) { Out((TUint32)aV); Out((TUint32)(aV >> 32)); }

// the CP's last WHERE_AM_I, or CP_RB_RPTR when it is further: the retire's interrupt can come before the CP writes
// the shadow, and the PDD retries a full ring only at the next retire
static TUint32 Space()
	{
	TUint32 a = (Blk[KShadow / 4] - Wptr - 1) & (KRingDw - 1), b = (R(ERptr) - Wptr - 1) & (KRingDw - 1);
	return a > b ? a : b;
	}

// CP_WHERE_AM_I (the rptr shadow, privileged), then CP_RB_WPTR through the GMU's AHB fence (Linux a6xx_flush,
// fenced_write: a write dropped while GX is collapsing shows in AHB_FENCE_STATUS bit 0; rewrite)
static void Flush()
	{
	Pkt7(ECpWhereAmI, 2);
	Out64(G(KShadow));
	Barrier();
	for (TInt i = 0; i < 100; ++i)
		{
		R(EWptr) = Wptr;
		Barrier();
		if (!(R(EAhbFenceStatus) & 1))
			return;
		++FenceDrops;
		Kern::NanoWait(10000);
		}
	}

static TBool Idle(TInt aMs)										// the ring drained and the GPU not busy (Linux a6xx_idle)
	{
	for (TInt i = 0; i <= aMs * 10; ++i)
		{
		if ((R(ERptr) == Wptr || Blk[KShadow / 4] == Wptr) && !(R(ERbbmStatus) & ~1u) && !(R(EIntStatus) & (1u << 23)))
			return ETrue;
		Kern::NanoWait(100000);
		}
	return EFalse;
	}

static void SayState(const char* aWhat)
	{
	Kern::Printf("[adreno] %s: rptr %x wptr %x rbbm status %08x status3 %08x int %08x cp int %08x hw fault %08x "
		"protect %08x", aWhat, (TUint32)R(ERptr), Wptr, (TUint32)R(ERbbmStatus), (TUint32)R(ERbbmStatus3),
		(TUint32)R(EIntStatus), (TUint32)R(ECpIntStatus), (TUint32)R(ECpHwFault), (TUint32)R(ECpProtStatus));
	}

// ---- the global block, its tables and the GPU's SMMU context (GX2)
static void CopySqe(const TNeoGpuFw& aFw)						// from the file's second word; again at every restart
	{
	const TUint32* sqe = (const TUint32*)aFw.iSqe.iData;
	for (TUint32 i = 0; i < (aFw.iSqe.iLen - 4) / 4; ++i)
		Blk[KSqe / 4 + i] = sqe[1 + i];
	Barrier();
	}

static TInt Global(const TNeoGpuFw& aFw)
	{
	const TUint32* sqe = (const TUint32*)aFw.iSqe.iData;
	if (!sqe || aFw.iSqe.iLen < 16 || aFw.iSqe.iLen - 4 > KBlkSize - KSqe)
		return KErrArgument;
	// Linux loads from the file's second word (dword 0 is not code) and needs a WHERE_AM_I-capable a630 SQE:
	// patched (low nibble 0xa, word 2's low nibble >= 1) or version >= 0x190
	TUint32 w0 = sqe[1], w2 = sqe[3];
	SqeVersion = w0 & 0xfff;
	if (!(((w0 & 0xf) == 0xa && (w2 & 0xf) >= 1) || SqeVersion >= 0x190))
		return KErrNotSupported;
	NKern::ThreadEnterCS();
	TInt r = Epoc::AllocPhysicalRam(KBlkSize, BlkPhys);
	DPlatChunkHw* chunk = NULL;
	if (r == KErrNone && (r = DPlatChunkHw::New(chunk, BlkPhys, KBlkSize, EMapAttrSupRw | EMapAttrBufferedNC)) != KErrNone)
		Epoc::FreePhysicalRam(BlkPhys, KBlkSize);
	NKern::ThreadLeaveCS();
	if (r != KErrNone)
		return r;
	Blk = (volatile TUint32*)chunk->LinearAddress();
	for (TUint32 i = 0; i < KBlkSize / 4; ++i)
		Blk[i] = 0;
	CopySqe(aFw);
	if ((r = Smmu_PtNew(GlobalPt, 0)) != KErrNone || (r = Smmu_PtNew(NullPt, KAdrenoVaStart)) != KErrNone)
		return r;
	struct { TUint32 iOff, iSize, iFlags; } const maps[] = { { KRing, KRingSize, ESmmuPtReadOnly },
		{ KMemptrs, 0x1000, 0 }, { KShadow, 0x1000, ESmmuPtPrivileged }, { KIbs, KSqe - KIbs, ESmmuPtReadOnly },
		{ KSqe, KBlkSize - KSqe, ESmmuPtReadOnly } };
	for (TUint i = 0; r == KErrNone && i < sizeof(maps) / sizeof(maps[0]); ++i)
		r = Smmu_PtMap(GlobalPt, KGlobalIova + maps[i].iOff, BlkPhys + maps[i].iOff, maps[i].iSize, maps[i].iFlags);
	return r;
	}

static TInt Context()
	{
	TInt r = Smmu_AttachSplit(KSmmuUnit, 0, KGpuCb, Smmu_PtRoot(NullPt), Smmu_PtRoot(GlobalPt));
	if (r != KErrNone)
		return r;
	Attached = ETrue;
	Dfc.SetDfcQ(NeoGpu_DfcQ() ? NeoGpu_DfcQ() : Kern::DfcQue0());	// with the PDD's retires and the watchdog
	WatchDfc.SetDfcQ(NeoGpu_DfcQ() ? NeoGpu_DfcQ() : Kern::DfcQue0());
	if ((r = A64_BindSpi(KSmmuCbIntId + KGpuCb, SmmuIsr, NULL)) == KErrNone)
		r = A64_BindSpi(KGpuIntId, GpuIsr, NULL);
	Bound = r == KErrNone;
	// let the CP reach bank 0 (CP_SMMU_TABLE_UPDATE): Linux's adreno_hw_init asks TZ when it offers the call
	ApertureAvail = Scm_IsAvailable(0x0c, 0x1b);
	if (ApertureAvail == 1)
		{
		const TUint64 args[4] = { 0xffff0000 | KGpuCb, 0xffffffff, 0xffffffff, 0xffffffff };
		TUint64 res[3];
		ApertureErr = Scm_Call(0x0c, 0x1b, 4, args, 4, res);
		}
	Kern::Printf("[adreno] smmu context: bank %d, ttbr1 %08x, null ttbr0 %08x; irqs -> %d; aperture scm %d -> %d", KGpuCb,
		(TUint32)Smmu_PtRoot(GlobalPt), (TUint32)Smmu_PtRoot(NullPt), r, ApertureAvail, ApertureErr);
	return r;
	}

// ---- Linux hw_init for A615, the register part (OOB GPU_SET is held by GX1 since its step 4)
static TUint32 HwInit()										// returns the GBIF halt bits read back
	{
	R(EGbifHalt) = 0;
	TUint32 halt = R(EGbifHalt);								// read back: the write has landed
	R(ERbbmGbifHalt) = 0;
	halt |= R(ERbbmGbifHalt);
	R(ETsbCntl) = 0;
	W64(ETsbBase, 0);											// no trusted range
	R(ETsbSize) = 0;
	for (TUint i = 0; i < 12; ++i)
		R(KAddrMode[i]) = 1;									// 64-bit addresses everywhere
	// clock gating: the generic CGC values (A615 is outside Linux's a615_family), SP clock off around the table
	R(ECgcMode) = 0x222;
	R(ECgcDelay) = 0x10111;
	R(ECgcHyst) = 0x5555;
	if (R(EClockCntl) != KA615ClockCntl)
		{
		R(ESptpracClk) &= ~1u;
		for (TUint i = 0; i < sizeof(KA615Hwcg) / sizeof(KA615Hwcg[0]); ++i)
			R(0x5000000 + 4 * KA615Hwcg[i].iOff) = KA615Hwcg[i].iVal;
		R(ESptpracClk) |= 1;
		R(EClockCntl) = KA615ClockCntl;
		}
	R(EVbifQos) = 3;											// Linux's else-branch, though A615 has a GBIF
	R(EBusyMasked) = 0xffffffff;
	const TUint64 trap = 0x1fffffffff000ull;
	W64(EUcheWriteRangeMax, trap + 0xfc0);
	W64(EUcheTrapBase, trap);
	W64(EUcheWriteThru, trap);
	W64(EUcheGmemMin, 0x100000);								// GMEM, 512 KB at 1 MB
	W64(EUcheGmemMax, 0x100000 + 512 * 1024 - 1);
	R(EUcheFilter) = 0x804;
	R(EUcheWays) = 4;
	R(ERoq2) = 0x010000c0;
	R(ERoq1) = 0x8040362c;
	R(EMemPool) = 128;
	R(EPcDbgEco) = 0x18000;										// A615's prim FIFO threshold
	R(ECpAhbCntl) = 1;											// AHB default slave response: error
	R(EPerfCntl) = 1;
	R(ECpPerfSel0) = 0;											// CP counter 0 always counts
	// UBWC: SDM670 is UBWC 2.0 with highest bank bit 14 -> hbb_lo 1, no level-2 swizzle disable, mode 0
	R(ERbNcMode) = 1u << 1;
	R(ETpl1NcMode) = 1u << 1;
	R(ESpNcMode) = 1u << 1;
	R(EUcheMode) = 1u << 21;
	R(ERbbmNcMode) = 0;
	R(EHangIntCntl) = 1u << 30 | 0x1fffff;
	R(EUcheClientPf) = 1u << 7 | 1;
	R(ECxBusyMask) = 0xff000000;
	R(EPwrCntSel0) = (R(EPwrCntSel0) & ~0xffu) | 1u << 5;
	R(EPwrCntEnable) = 1;
	R(EProtCntl) = 0xb;											// protection on, fault on violation, last span to the end
	for (TUint i = 0; i < 32; ++i)
		R(EProt0 + 4 * i) = KA630Protect[i];
	R(EIntMask) = KIntMask;
	Barrier();
	return halt;
	}

static TInt StartCp()
	{
	W64(ESqeBase, G(KSqe));
	W64(ERbBase, G(KRing));
	R(ERbCntl) = 0x0800020c;									// 32 KB, 32-byte blocks, NO_UPDATE (no hardware shadow)
	W64(ERptrAddr, G(KShadow));
	Blk[KShadow / 4] = 0;
	Wptr = 0;
	CurAs = NULL;
	Barrier();
	R(ESqeCntl) = 1;											// the SQE starts
	static const TUint32 KMeInit[8] = { 0x2f, 3, 0x20000000, 0, 0, 0, 0, 0 };	// multiple contexts, error detection
	Pkt7(ECpMeInit, 8);
	for (TInt i = 0; i < 8; ++i)
		Out(KMeInit[i]);
	Flush();
	if (!Idle(100))
		{
		SayState("cp_me_init: not idle");
		return KErrTimedOut;
		}
	Kern::Printf("[adreno] cp_me_init: idle, rptr %x shadow %x", (TUint32)R(ERptr), Blk[KShadow / 4]);
	return KErrNone;
	}

// ---- the zap shader through PAS 13 (Linux zap_shader_load_mdt): the .mdt to TZ, the load segment into the
// carve-out, auth_and_reset. Once per boot.
static TUint32 Word(const TUint8* aP) { return aP[0] | aP[1] << 8 | aP[2] << 16 | (TUint32)aP[3] << 24; }

static TInt Zap(const TNeoGpuFw& aFw)
	{
	const TNeoGpuBlob& mdt = aFw.iZapMdt;
	if (!mdt.iData)
		return KErrNotFound;
	if (mdt.iLen < 0x34)
		return KErrCorrupt;
	TUint32 phoff = Word(mdt.iData + 28), phnum = mdt.iData[44] | mdt.iData[45] << 8;
	if (phoff + 32 * phnum > mdt.iLen)
		return KErrCorrupt;
	TInt r;
	for (TInt i = 0; (r = Pas_Begin(KZapPas, mdt.iData, mdt.iLen, KZapPhys, KZapSize)) == KErrInUse && i < 50; ++i)
		NKern::Sleep(NKern::TimerTicks(100));					// the ADSP or Venus may be loading
	if (r != KErrNone)
		return r;
	for (TUint32 i = 0; i < phnum && r == KErrNone; ++i)
		{
		const TUint8* ph = mdt.iData + phoff + 32 * i;
		TUint32 off = Word(ph + 4), filesz = Word(ph + 16), memsz = Word(ph + 20), flags = Word(ph + 24);
		if (Word(ph) != 1 || ((flags >> 24) & 7) == 2 || !memsz || !filesz)
			continue;											// not a load segment, the hash segment, or no file data
		const TUint8* data = i < (TUint32)KNeoGpuZapSegs && aFw.iZapSeg[i].iData && aFw.iZapSeg[i].iLen >= filesz ?
			aFw.iZapSeg[i].iData : off + filesz <= mdt.iLen ? mdt.iData + off : NULL;	// .bNN, else a whole ELF
		r = data ? Pas_Segment(i, 0, data, filesz) : KErrNotFound;
		if (!data)
			Kern::Printf("[adreno] zap: segment %d (%d bytes) not loaded by GPUINIT", i, filesz);
		}
	if (r != KErrNone)
		{
		Pas_Abort();
		return r;
		}
	return Pas_End();
	}

static TInt Secure(const TNeoGpuFw& aFw, TBool aSecvid)
	{
	if (ZapErr == 1)											// once: a refusal isn't retried
		{
		ZapErr = Zap(aFw);
		ZapLoaded = ZapErr == KErrNone;
		Kern::Printf("[adreno] zap (pas %d at %08x): %d", KZapPas, KZapPhys, ZapErr);
		}
	if (ZapLoaded)
		{
		Pkt7(ECpSetSecureMode, 1);
		Out(0);
		Flush();
		if (!Idle(100))
			{
			SayState("set_secure_mode 0: not idle");
			return KErrTimedOut;
			}
		return KErrNone;
		}
	if (!aSecvid)
		return KErrAccessDenied;								// the caller may retry with the SECVID write
	Kern::Printf("[adreno] no zap: RBBM_SECVID_TRUST_CNTL = 0 (Linux's no-zap path; faults on a secure device)");
	R(ESecvidTrust) = 0;
	Barrier();
	return KErrNone;
	}

TInt Adreno_Init(const TNeoGpuFw& aFw, TBool aSecvid)
	{
	if (Adreno_Running())
		return KErrNone;
	// shortcut: a failed start (or a failed recovery) stays failed until a reboot; no GMU restart from cold
	if (Cp == ECpStarting || Cp == ECpFailed)
		return Cp == ECpFailed ? CpErr : KErrInUse;
	TInt r;
	Fw = &aFw;
	if (!PwrLock)
		{
		NKern::ThreadEnterCS();
		r = Kern::MutexCreate(PwrLock, _L("AdrenoPwr"), KMutexOrdGeneral1);
		NKern::ThreadLeaveCS();
		if (r != KErrNone)
			return r;
		}
	if (Cp == ECpOff)
		{
		Cp = ECpStarting;
		if ((r = Global(aFw)) != KErrNone)
			return Fail(ECpFailed, r, "sqe (a630, >= 0x190 or patched), global block and tables");
		Kern::Printf("[adreno] sqe version %x (%d bytes); global block %08x at gpu %x%08x", SqeVersion, aFw.iSqe.iLen,
			(TUint32)BlkPhys, (TUint32)(G(0) >> 32), (TUint32)G(0));
		if ((r = Context()) != KErrNone)
			return Fail(ECpFailed, r, "adreno smmu gpu context (bank 0) / irqs");
		TUint32 halt = HwInit();
		Kern::Printf("[adreno] hw init: gbif halt %x, clock cntl %08x, int mask %08x, protect cntl %08x, rbbm status %08x",
			halt, (TUint32)R(EClockCntl), (TUint32)R(EIntMask), (TUint32)R(EProtCntl), (TUint32)R(ERbbmStatus));
		if ((r = StartCp()) != KErrNone)
			return Fail(ECpFailed, r, "cp_me_init");
		}
	if ((r = Secure(aFw, aSecvid)) != KErrNone)
		return Fail(r == KErrAccessDenied ? ECpZapRefused : ECpFailed, r == KErrAccessDenied ? ZapErr : r,
			r == KErrAccessDenied ? "zap refused (gpu cp secvid: try the SECVID write)" : "set_secure_mode 0");
	R(EH2gSet) = 1u << (22 + 8);								// clear OOB BOOT_SLUMBER: the GMU leaves its boot mode
	Secvid = aSecvid;
	Cp = ECpRunning;
	CpWhat = "";
	Kern::Printf("[adreno] cp running: rptr %x, rbbm status %08x", (TUint32)R(ERptr), (TUint32)R(ERbbmStatus));
	return KErrNone;
	}

// ---- address spaces and submits
TInt Adreno_AddrSpaceCreate(SAdrenoAs*& aAs)
	{
	NKern::ThreadEnterCS();
	SAdrenoAs* as = (SAdrenoAs*)Kern::AllocZ(sizeof(SAdrenoAs));
	NKern::ThreadLeaveCS();
	if (!as)
		return KErrNoMemory;
	TInt r = Smmu_PtNew(as->iPt, KAdrenoVaStart);
	if (r != KErrNone)
		{
		NKern::ThreadEnterCS();
		Kern::Free(as);
		NKern::ThreadLeaveCS();
		return r;
		}
	as->iLastFence = RetiredFence;
	aAs = as;
	return KErrNone;
	}

TInt Adreno_AddrSpaceDestroy(SAdrenoAs* aAs)
	{
	if (!aAs)
		return KErrNone;
	NKern::FMWait(&RingLock);
	TBool busy = !Adreno_Retired(aAs->iLastFence);
	if (!busy && CurAs == aAs)
		{
		// its last submit was the ring's last and it retired: the GPU is idle, so the CPU may point bank 0 elsewhere
		Smmu_SetTtbr0(KSmmuUnit, KGpuCb, Smmu_PtRoot(NullPt));
		CurAs = NULL;
		}
	NKern::FMSignal(&RingLock);
	if (busy)
		return KErrInUse;
	Smmu_PtFree(aAs->iPt);
	NKern::ThreadEnterCS();
	Kern::Free(aAs);
	NKern::ThreadLeaveCS();
	return KErrNone;
	}

TInt Adreno_Map(SAdrenoAs* aAs, TUint64 aIova, TPhysAddr aPhys, TUint32 aSize, TBool aReadOnly)
	{
	return aAs ? Smmu_PtMap(aAs->iPt, aIova, aPhys, aSize, ESmmuPtNotGlobal | (aReadOnly ? ESmmuPtReadOnly : 0)) :
		KErrArgument;
	}

void Adreno_Unmap(SAdrenoAs* aAs, TUint64 aIova, TUint32 aSize)
	{
	if (!aAs)
		return;
	Smmu_PtUnmap(aAs->iPt, aIova, aSize);
	if (Attached)
		Smmu_TlbiAll(KSmmuUnit, KGpuCb);						// every table shares ASID 0
	}

// Linux a6xx_set_pagetable (A6xx): protected mode off, the perf counter SRAM cleared, CP_SMMU_TABLE_UPDATE on bank 0,
// TTBR0 noted in memptrs, UCHE invalidated, the SRAM clear awaited, protected mode on
static void SwitchInRing(SAdrenoAs* aAs)
	{
	TUint64 ttbr = Smmu_PtRoot(aAs->iPt);						// ASID 0
	Pkt7(ECpSetProtectedMode, 1);
	Out(0);
	Pkt4(ERegSramInitCmd, 1);
	Out(1);
	Pkt7(ECpSmmuTableUpdate, 4);
	Out((TUint32)ttbr);
	Out((TUint32)(ttbr >> 32) & 0xffff);
	Out(0);														// CONTEXTIDR
	Out(KGpuCb);
	Pkt7(ECpMemWrite, 5);
	Out64(G(KMemptrs + 4 * EMemTtbr0));
	Out64(ttbr);
	Out(Seqno + 1);
	Pkt7(ECpEventWrite, 1);
	Out(EEvCacheInvalidate);
	Pkt7(ECpWaitRegMem, 6);
	Out(3);														// WRITE_EQ, a register
	Out(ERegSramInitStatus);
	Out(0);
	Out(1);														// reference
	Out(1);														// mask
	Out(0);
	Pkt7(ECpSetProtectedMode, 1);
	Out(1);
	}

TInt Adreno_Submit(SAdrenoAs* aAs, TUint64 aIb, TUint32 aIbDwords, TUint32& aFence)
	{
	if (Cp != ECpRunning)
		return KErrNotReady;
	if (!aAs || !aIbDwords || aIbDwords > 0xfffff)
		return KErrArgument;
	NKern::FMWait(&RingLock);
	TBool sw = aAs != CurAs;
	TInt r = KErrNone;
	if (sw && CpuSwitch && !Adreno_Retired(LastFence))
		r = KErrInUse;											// shortcut: CPU switches only between idle points
	else if (Space() < 64)
		r = KErrOverflow;										// shortcut: no waiting for ring space (GX4/GX5)
	if (r != KErrNone)
		{
		NKern::FMSignal(&RingLock);
		return r;
		}
	if (sw)
		{
		if (CpuSwitch)
			Smmu_SetTtbr0(KSmmuUnit, KGpuCb, Smmu_PtRoot(aAs->iPt));
		else
			SwitchInRing(aAs);
		CurAs = aAs;
		}
	Pkt7(ECpEventWrite, 1);
	Out(EEvCcuInvalidateDepth);
	Pkt7(ECpEventWrite, 1);
	Out(EEvCcuInvalidateColor);
	Pkt7(ECpIndirectBuffer, 3);
	Out64(aIb);
	Out(aIbDwords);
	TUint32 f = ++Seqno;
	Pkt4(ERegScratch2, 1);
	Out(f);
	Pkt7(ECpEventWrite, 4);										// the fence to memptrs, then the interrupt
	Out(EEvCacheFlushTs | 1u << 31);
	Out64(G(KMemptrs + 4 * EMemFence));
	Out(f);
	Flush();
	aAs->iLastFence = LastFence = aFence = f;
	ArmLocked();
	NKern::FMSignal(&RingLock);
	return KErrNone;
	}

// ---- GX5: hang recovery, idle collapse. Facts from Linux a6xx_gpu.c (a6xx_recover, a6xx_gpu_sw_reset,
// a6xx_bus_clear_pending_transactions); the code is ours.
static void PwrWait() { NKern::ThreadEnterCS(); Kern::MutexWait(*PwrLock); }
static void PwrSignal() { Kern::MutexSignal(*PwrLock); NKern::ThreadLeaveCS(); }
static void SetCp(TCpState aState) { NKern::FMWait(&RingLock); Cp = aState; NKern::FMSignal(&RingLock); }

static TBool Spin(TUint32 aReg, TUint32 aMask)					// up to 10 ms for every aMask bit in aReg
	{
	for (TInt i = 0; i < 1000; ++i)
		{
		if ((R(aReg) & aMask) == aMask)
			return ETrue;
		Kern::NanoWait(10000);
		}
	return EFalse;
	}

static TBool BusHalt(TBool aGx)									// GBIF: (aGx: the GX side,) new client requests, all AXI
	{
	TBool ok = ETrue;
	if (aGx)
		{
		R(ERbbmGbifHalt) = 1;
		ok = Spin(ERbbmGbifHaltAck, 1);
		}
	R(EGbifHalt) = 1;
	ok = Spin(EGbifHaltAck, 1) && ok;
	R(EGbifHalt) = 2;
	ok = Spin(EGbifHaltAck, 2) && ok;
	R(EGbifHalt) = 0;											// HwInit clears RBBM_GBIF_HALT
	return ok;
	}

// the GPU's state again after a reset or a GX collapse (as Linux's hw_init after every resume): the SQE from the kept
// firmware, the a6xx registers, CP_ME_INIT, secure mode 0 (the zap stays loaded), OOB BOOT_SLUMBER cleared
static TInt Restart()
	{
	CopySqe(*Fw);
	R(EIntClear) = ~0u;
	HwInit();
	TInt r = StartCp();
	if (r == KErrNone)
		r = Secure(*Fw, Secvid);
	if (r == KErrNone)
		R(EH2gSet) = 1u << (22 + 8);
	return r;
	}

static TInt GxCycle()											// GX off and on through the GMU, then Restart
	{
	R(EIntMask) = 0;
	GxOff = ETrue;
	TInt off = Gmu_GxOff(), r = Gmu_GxOn();
	if (r == KErrNone)
		{
		GxOff = EFalse;
		r = Restart();
		}
	Kern::Printf("[adreno] gx cycle: off %d, on + cp restart %d", off, r);
	return r;
	}

static void Recover()											// the watchdog, PwrLock held
	{
	NKern::FMWait(&RingLock);
	TBool hung = Cp == ECpRunning && !Adreno_Retired(LastFence) && RetiredFence == WatchFence;
	if (hung)
		Cp = ECpRecovering;
	TUint32 fence = RetiredFence + 1, t0 = NKern::TickCount();
	NKern::FMSignal(&RingLock);
	if (!hung)
		return;													// it retired after all
	Kern::Printf("[adreno] hang %d: fence %d not retired in %d ms (seq %d, retired %d, cb0 ttbr0 %08x)", Hangs + 1,
		fence, KHangMs, Seqno, RetiredFence, (TUint32)Smmu_Ttbr0(KSmmuUnit, KGpuCb));
	SayState("hang");
	Kern::Printf("[adreno] hang: ib1 %x%08x rem %d, ib2 %x%08x rem %d, scratch2 %d, memptrs fence %d, shadow %x",
		(TUint32)R(EIb1Base + 4), (TUint32)R(EIb1Base), (TUint32)R(EIb1Rem), (TUint32)R(EIb2Base + 4),
		(TUint32)R(EIb2Base), (TUint32)R(EIb2Rem), (TUint32)R(ECpScratch2), Mem()[EMemFence], Blk[KShadow / 4]);
	R(EIntMask) = 0;
	R(ESqeCntl) = 3;											// the SQE halted first
	TBool drained = BusHalt(ETrue);
	R(ERbbmSwReset) = 1;										// the GX core blocks: asserted >= 100 us
	TUint32 posted = R(ERbbmSwReset);							// read back (a "(void)R()" reads nothing in C++)
	Kern::NanoWait(101000);
	R(ERbbmSwReset) = 0;
	posted |= R(ERbbmSwReset);
	(void)posted;
	Kern::NanoWait(1000);
	Gmu_SptpracOn();
	NKern::FMWait(&RingLock);
	Mem()[EMemFence] = RetiredFence = Seqno;					// every fence in the ring is done: the PDD sorts them
	HungFence = fence;
	++Hangs;
	NKern::FMSignal(&RingLock);
	ErrIrqs = 0;
	Printed = 0;
	TInt r = Restart();
	if (r != KErrNone)
		{
		Kern::Printf("[adreno] hang %d: cp restart after the soft reset -> %d; GX power cycle", Hangs, r);
		r = GxCycle();
		}
	RecoverMs = Ms(NKern::TickCount() - t0);
	if (r != KErrNone)
		{
		CpErr = r;
		CpWhat = "hang recovery";
		}
	SetCp(r == KErrNone ? ECpRunning : ECpFailed);
	Kern::Printf("[adreno] hang %d: %s in %d ms (bus drain %s); fences %d..%d dropped", Hangs, r == KErrNone ?
		"recovered" : "NOT recovered (gpu stays off until a reboot)", RecoverMs, drained ? "ok" : "timed out", fence,
		Seqno);
	}

static TInt WakeLocked()										// PwrLock held, Cp == ECpSlumber
	{
	TUint32 t0 = NKern::TickCount();
	TInt r = Gmu_GxOn();
	if (r == KErrNone)
		{
		GxOff = EFalse;
		r = Restart();
		}
	++Wakes;
	WakeMs = Ms(NKern::TickCount() - t0);
	if (r != KErrNone)
		{
		CpErr = r;
		CpWhat = "wake (gx on, cp restart)";
		Kern::Printf("[adreno] wake -> %d", r);
		}
	SetCp(r == KErrNone ? ECpRunning : ECpFailed);
	return r;
	}

TInt Adreno_GxOnDo(TInt (*aFn)(TAny*), TAny* aPtr)
	{
	if (!PwrLock)
		return KErrNotReady;									// no CP yet
	PwrWait();
	TInt r = Cp == ECpRunning && !GxOff ? aFn(aPtr) : KErrNotReady;
	PwrSignal();
	return r;
	}

TInt Adreno_Wake()
	{
	if (Cp != ECpSlumber)
		return Cp == ECpRunning ? KErrNone : KErrNotReady;
	PwrWait();
	TInt r = Cp == ECpSlumber ? WakeLocked() : Cp == ECpRunning ? KErrNone : KErrNotReady;
	PwrSignal();
	return r;
	}

// Linux a6xx_pm_suspend's order for a legacy GMU: the GPU idle, the bus drained, then the GMU's slumber (qcom_gmu.cpp)
static void Slumber()											// the watchdog, PwrLock held
	{
	NKern::FMWait(&RingLock);
	TBool idle = Cp == ECpRunning && Adreno_Retired(LastFence) && !Watching;
	if (idle)
		Cp = ECpSlumber;										// submits now answer KErrNotReady: Adreno_Wake
	NKern::FMSignal(&RingLock);
	if (!idle)
		return;
	if (!Idle(10))
		{
		SetCp(ECpRunning);
		return;
		}
	R(EIntMask) = 0;
	R(EIntClear) = ~0u;
	BusHalt(EFalse);
	GxOff = ETrue;
	Barrier();
	++Slumbers;
	TInt r = Gmu_GxOff();
	if (r != KErrNone)
		{
		Kern::Printf("[adreno] slumber -> %d: GX on again", r);
		WakeLocked();
		}
	}

static void WatchFn(TAny*)
	{
	TUint32 now = NKern::TickCount();
	TBool hook = EFalse, hang = EFalse, sleep = EFalse;
	NKern::FMWait(&RingLock);
	Watching = EFalse;
	if (Cp == ECpRunning)
		{
		TUint32 f = Mem()[EMemFence];
		if (After(f, RetiredFence) && f != RetiredFence)
			{
			RetiredFence = f;									// a retire whose interrupt hasn't come (or won't)
			hook = ETrue;
			}
		if (!Adreno_Retired(LastFence))
			{
			IdleTick = now;
			if (RetiredFence != WatchFence)
				{
				WatchFence = RetiredFence;
				WatchTick = now;
				}
			hang = Ms(now - WatchTick) >= (TUint32)KHangMs;
			Watching = !hang;
			}
		else if (IdleMs)
			{
			sleep = Ms(now - IdleTick) >= IdleMs;
			Watching = !sleep;
			}
		if (Watching)
			WatchTimer.OneShot(NKern::TimerTicks(KWatchMs));
		}
	NKern::FMSignal(&RingLock);
	if (hang || sleep)
		{
		PwrWait();
		if (hang)
			Recover();
		else
			Slumber();
		PwrSignal();
		hook = hook || hang;
		}
	if (hook && Hook)
		Hook(HookPtr);
	}

void Adreno_Faults(TUint32& aHangs, TUint32& aHungFence, TUint32& aSmmuFaults, TUint32& aFaultFence)
	{
	aHangs = Hangs;
	aHungFence = HungFence;
	aSmmuFaults = Faults;
	aFaultFence = FaultFence;
	}

// ---- the monitor: "gpu cp [secvid]", "gpu selftest [cpu]", "gpu hang", "gpu stress SECS", "gpu idle [on [MS]|off]"
// (each line < 256 bytes)
static TBool Eq(const TPtrC8& aWord, const char* aLit)
	{
	TInt n = 0;
	while (aLit[n])
		++n;
	return aWord.Length() == n && memcompare(aWord.Ptr(), n, (const TUint8*)aLit, n) == 0;
	}

void Adreno_Status()
	{
	static const char* const KCp[] = { "off", "starting", "zap refused", "running", "failed", "recovering", "slumber" };
	A64Mon_Say("adreno: cp %s %d %s; sqe %x; aperture scm %d -> %d; zap %d; %s switch; seq %d retired %d; irqs %d "
		"(errors %d) smmu faults %d; fence drops %d", KCp[Cp], CpErr, CpWhat, SqeVersion, ApertureAvail, ApertureErr,
		ZapErr, CpuSwitch ? "cpu" : "cp", Seqno, RetiredFence, Irqs, ErrIrqs, Faults, FenceDrops);
	A64Mon_Say("adreno: hangs %d (last fence %d, recovery %d ms); idle collapse %s %d ms: slumbers %d, wakes %d (last %d "
		"ms)%s", Hangs, HungFence, RecoverMs, IdleMs ? "on" : "off", IdleMs, Slumbers, Wakes, WakeMs,
		GxOff ? "; GX off" : "");
	if (Attached && !GxOff)
		A64Mon_Say("adreno: rptr %x wptr %x shadow %x; rbbm status %08x int %08x; cb0 ttbr0 %08x; memptrs fence %d "
			"ttbr0 %08x", (TUint32)R(ERptr), Wptr, Blk[KShadow / 4], (TUint32)R(ERbbmStatus), (TUint32)R(EIntStatus),
			(TUint32)Smmu_Ttbr0(KSmmuUnit, KGpuCb), Mem()[EMemFence], Mem()[EMemTtbr0]);
	}

static TBool Wait(TUint32 aFence, TInt& aMs)					// the IRQ-driven retire, up to 1 s
	{
	for (aMs = 0; aMs < 1000; ++aMs)
		{
		if (Adreno_Retired(aFence))
			return ETrue;
		NKern::Sleep(NKern::TimerTicks(1));
		}
	return Adreno_Retired(aFence);
	}

static TUint32 MemWrite(TUint32 aAt, TUint64 aIova, TUint32 aValue)	// a CP_MEM_WRITE into the kernel IB page
	{
	volatile TUint32* ib = Ibs() + aAt;
	ib[0] = Type7(ECpMemWrite, 3);
	ib[1] = (TUint32)aIova;
	ib[2] = (TUint32)(aIova >> 32);
	ib[3] = aValue;
	return 4;
	}

// one kernel IB under aAs: its fence, whether it retired (and in how many ms), and the step's verdict line
static TBool Run(SAdrenoAs* aAs, TUint32 aIbAt, TUint32 aDwords, TUint32& aFence, TInt& aMs)
	{
	Barrier();
	TInt r = Adreno_Submit(aAs, G(KIbs + 4 * aIbAt), aDwords, aFence);
	if (r != KErrNone)
		{
		A64Mon_Say("selftest: submit -> %d", r);
		aFence = 0;
		return EFalse;
		}
	return Wait(aFence, aMs);
	}

static void SelfTest(TBool aCpu)
	{
	if (Adreno_Wake() != KErrNone)
		{
		A64Mon_Say("selftest: the CP is not running (gpu cp first; see the adreno line of 'gpu')");
		return;
		}
	if (aCpu != CpuSwitch)
		{
		if (!Adreno_Retired(LastFence))
			{
			A64Mon_Say("selftest: the GPU is still busy (fence %d, retired %d): no mode change", LastFence, RetiredFence);
			return;
			}
		CpuSwitch = aCpu;
		}
	// 1. two address spaces, one buffer page each: A's at the VA start, B's 1 MB up (A's address unmapped in B)
	const TUint64 vaA = KAdrenoVaStart, vaB = KAdrenoVaStart + 0x100000;
	const TUint32 KPoison = 0xdeaddead, KA1 = 0x600d000a, KB = 0x600d000b, KBad = 0xbad0000b, KA2 = 0x600d00a2;
	SAdrenoAs *a = NULL, *b = NULL;
	TPhysAddr bufPhys = 0;
	DPlatChunkHw* chunk = NULL;
	NKern::ThreadEnterCS();
	TInt r = Epoc::AllocPhysicalRam(0x2000, bufPhys);
	if (r == KErrNone && (r = DPlatChunkHw::New(chunk, bufPhys, 0x2000, EMapAttrSupRw | EMapAttrBufferedNC)) != KErrNone)
		Epoc::FreePhysicalRam(bufPhys, 0x2000);
	NKern::ThreadLeaveCS();
	if (r == KErrNone)
		r = Adreno_AddrSpaceCreate(a);
	if (r == KErrNone)
		r = Adreno_AddrSpaceCreate(b);
	if (r == KErrNone)
		r = Adreno_Map(a, vaA, bufPhys, 0x1000, EFalse);
	if (r == KErrNone)
		r = Adreno_Map(b, vaB, bufPhys + 0x1000, 0x1000, EFalse);
	volatile TUint32* bufA = chunk ? (volatile TUint32*)chunk->LinearAddress() : NULL;
	volatile TUint32* bufB = bufA ? bufA + 0x400 : NULL;
	if (bufA)
		bufA[0] = bufB[0] = KPoison;
	A64Mon_Say("selftest 1: as A %08x, as B %08x; buf A %08x at %x%08x, buf B %08x at %x%08x; %s switch -> %d",
		r == KErrNone ? (TUint32)Smmu_PtRoot(a->iPt) : 0, r == KErrNone ? (TUint32)Smmu_PtRoot(b->iPt) : 0,
		(TUint32)bufPhys, (TUint32)(vaA >> 32), (TUint32)vaA, (TUint32)bufPhys + 0x1000, (TUint32)(vaB >> 32),
		(TUint32)vaB, CpuSwitch ? "cpu" : "cp", r);
	TInt passed = r == KErrNone ? 1 : 0;
	TBool alive = ETrue;
	TUint32 f = 0;
	TInt ms = 0;
	if (passed)
		{
		// 2. under A: CP_MEM_WRITE of a known value to A's buffer, then the fence and the interrupt
		TUint32 faults = Faults;
		TUint32 n = MemWrite(0, vaA, KA1);
		alive = Run(a, 0, n, f, ms);
		TUint32 ttbr0 = (TUint32)Smmu_Ttbr0(KSmmuUnit, KGpuCb), want = (TUint32)Smmu_PtRoot(a->iPt);
		TBool ok = alive && bufA[0] == KA1 && Faults == faults;
		A64Mon_Say("selftest 2: fence %d %s in %d ms (irqs %d); buf A %08x (want %08x); cb0 ttbr0 %08x (A %08x); "
			"faults +%d -> %s", f, alive ? "retired" : "NOT retired", ms, Irqs, bufA[0], KA1, ttbr0, want,
			Faults - faults, ok ? "PASS" : "FAIL");
		if (!ok && ttbr0 != want && !CpuSwitch)
			A64Mon_Say("selftest 2: the CP's CP_SMMU_TABLE_UPDATE did not reach bank 0 (aperture): reboot, then "
				"'gpu selftest cpu'");
		if (!alive)
			A64Mon_Say("selftest 2: memptrs fence %d; rptr %x wptr %x; rbbm status %08x int %08x; cp hw fault %08x",
				Mem()[EMemFence], (TUint32)R(ERptr), Wptr, (TUint32)R(ERbbmStatus), (TUint32)R(EIntStatus),
				(TUint32)R(ECpHwFault));
		passed += ok;
		}
	if (passed == 2)
		{
		// 3. under B: a write to B's own buffer, then one to A's address (not mapped in B): an SMMU fault, A untouched
		TUint32 faults = Faults, n = MemWrite(0x40, vaB, KB);
		n += MemWrite(0x40 + n, vaA, KBad);
		alive = Run(b, 0x40, n, f, ms);
		for (TInt i = 0; i < 100 && Faults == faults; ++i)
			NKern::Sleep(NKern::TimerTicks(1));					// the fault's interrupt
		TUint64 far = 0;
		TUint32 fsynr = 0, sid = 0, fsr = Faults == faults ? Smmu_BankFault(KSmmuUnit, KGpuCb, far, fsynr, sid) : 0;
		if (Faults != faults)
			fsr = FaultFsr, far = FaultFar, fsynr = FaultFsynr, sid = FaultSid;
		TBool ok = alive && bufB[0] == KB && bufA[0] == KA1 && fsr && (far & ((1ull << 48) - 1)) == vaA;
		A64Mon_Say("selftest 3: fence %d %s; buf B %08x (want %08x), buf A %08x (want %08x); faults +%d (%s): fsr %08x "
			"far %x%08x fsynr0 %08x sid %x -> %s", f, alive ? "retired" : "NOT retired", bufB[0], KB, bufA[0], KA1,
			Faults - faults, Faults != faults ? "irq" : "polled", fsr, (TUint32)(far >> 32), (TUint32)far, fsynr, sid,
			ok ? "PASS" : "FAIL");
		passed += ok;
		}
	if (passed >= 2 && alive)
		{
		// 4. back on A after the fault: the GPU still runs and A's table is back
		TUint32 n = MemWrite(0x80, vaA, KA2);
		alive = Run(a, 0x80, n, f, ms);
		TBool ok = alive && bufA[0] == KA2;
		A64Mon_Say("selftest 4: back on A: fence %d %s in %d ms; buf A %08x (want %08x); rbbm status %08x int %08x -> %s",
			f, alive ? "retired" : "NOT retired", ms, bufA[0], KA2, (TUint32)R(ERbbmStatus), (TUint32)R(EIntStatus),
			ok ? "PASS" : "FAIL");
		passed += ok;
		}
	// clean up only what the GPU can't still touch
	TBool idle = Adreno_Retired(LastFence);
	if (idle)
		{
		Adreno_AddrSpaceDestroy(a);
		Adreno_AddrSpaceDestroy(b);
		NKern::ThreadEnterCS();
		if (chunk)
			{
			chunk->Close(NULL);
			Epoc::FreePhysicalRam(bufPhys, 0x2000);
			}
		NKern::ThreadLeaveCS();
		}
	A64Mon_Say("selftest: %d/4 passed (%s switch)%s", passed, CpuSwitch ? "cpu" : "cp",
		idle ? "" : "; the GPU is still busy: buffers kept (the watchdog recovers a hang within 1 s)");
	}

// "gpu hang": a CP_WAIT_REG_MEM on a memptrs word that never comes, in a test address space; the watchdog must find
// it, recover, and a CP_MEM_WRITE must run after
const TUint32 KHangIb = 0xc0, KStressIb = 0x100;				// kernel IB page slots (dwords)

static void HangTest()
	{
	SAdrenoAs* as = NULL;
	TInt r = Adreno_Wake();
	if (r == KErrNone)
		r = Adreno_AddrSpaceCreate(as);
	if (r != KErrNone)
		{
		A64Mon_Say("gpu hang: %d (the CP is not running, or no memory)", r);
		return;
		}
	Mem()[EMemHang] = Mem()[EMemCheck] = 0;
	volatile TUint32* ib = Ibs() + KHangIb;
	const TUint64 at = G(KMemptrs + 4 * EMemHang);
	ib[0] = Type7(ECpWaitRegMem, 6);
	ib[1] = 0x13;												// equal, memory
	ib[2] = (TUint32)at;
	ib[3] = (TUint32)(at >> 32);
	ib[4] = 0xcafe;												// never written
	ib[5] = ~0u;
	ib[6] = 16;
	Barrier();
	TUint32 hangs = Hangs, f = 0, t0 = NKern::TickCount();
	r = Adreno_Submit(as, G(KIbs + 4 * KHangIb), 7, f);
	while (r == KErrNone && (Hangs == hangs || Cp == ECpRecovering) && Ms(NKern::TickCount() - t0) < 5000)
		NKern::Sleep(NKern::TimerTicks(5));
	TUint32 seen = Ms(NKern::TickCount() - t0);
	if (r != KErrNone || Hangs == hangs)
		{
		A64Mon_Say("gpu hang: submit %d, fence %d; no recovery in %d ms (retired %d) -> FAIL", r, f, seen, RetiredFence);
		return;													// the address space stays: the GPU may still use it
		}
	TUint32 g = 0, n = MemWrite(KHangIb + 8, G(KMemptrs + 4 * EMemCheck), 0x600d0005);
	TInt ms = 0;
	TBool alive = Cp == ECpRunning && Run(as, KHangIb + 8, n, g, ms);
	TBool ok = alive && Mem()[EMemCheck] == 0x600d0005 && HungFence == f;
	A64Mon_Say("gpu hang: fence %d (hang %d at fence %d) recovered %d ms after the submit, recovery %d ms; then fence "
		"%d %s in %d ms, write %08x -> %s", f, Hangs, HungFence, seen, RecoverMs, g, alive ? "retired" : "NOT retired", ms,
		Mem()[EMemCheck], ok ? "PASS" : "FAIL");
	if (Adreno_Retired(LastFence))
		Adreno_AddrSpaceDestroy(as);
	}

// "gpu stress SECS": a thread submits CP_MEM_WRITEs for SECS seconds, alternating two address spaces (a TTBR0 switch
// each time), and checks each value; progress every minute and the result go to the kernel log
static volatile TUint32 StressOn;
static TUint32 StressSecs;

// GX6 "gpu stress SECS load [N]": each stress IB also calls an IB2 of 255 CP_MEM_WRITEs N times (default 64, up to
// 190), CP work for the GMU's busy counter and DCVS to see. The IB2 is on the second IB page (Global maps all six).
const TUint32 KLoadIb2 = 0x400, KLoadWrites = 255, KLoadMaxCalls = 190;	// kernel IB page slots: calls end at 0x3fc
static TUint32 StressLoad;

static void LoadIb2()
	{
	for (TUint32 i = 0; i < KLoadWrites; ++i)
		MemWrite(KLoadIb2 + 4 * i, G(KMemptrs + 4 * EMemLoad), i);
	}

static TUint32 LoadCalls(TUint32 aAt)							// StressLoad CP_INDIRECT_BUFFERs to the IB2 at slot aAt
	{
	const TUint64 ib2 = G(KIbs + 4 * KLoadIb2);
	volatile TUint32* ib = Ibs() + aAt;
	for (TUint32 i = 0; i < StressLoad; ++i, ib += 4)
		{
		ib[0] = Type7(ECpIndirectBuffer, 3);
		ib[1] = (TUint32)ib2;
		ib[2] = (TUint32)(ib2 >> 32);
		ib[3] = 4 * KLoadWrites;
		}
	return 4 * StressLoad;
	}

static TInt StressThread(TAny*)
	{
	SAdrenoAs* as[2] = { NULL, NULL };
	TPhysAddr phys = 0;
	DPlatChunkHw* chunk = NULL;
	NKern::ThreadEnterCS();
	TInt r = Epoc::AllocPhysicalRam(0x2000, phys);
	if (r == KErrNone && (r = DPlatChunkHw::New(chunk, phys, 0x2000, EMapAttrSupRw | EMapAttrBufferedNC)) != KErrNone)
		Epoc::FreePhysicalRam(phys, 0x2000);
	NKern::ThreadLeaveCS();
	for (TInt i = 0; i < 2 && r == KErrNone; ++i)
		if ((r = Adreno_AddrSpaceCreate(as[i])) == KErrNone)
			r = Adreno_Map(as[i], KAdrenoVaStart, phys + 0x1000 * i, 0x1000, EFalse);
	TUint32 t0 = NKern::TickCount(), last = t0, hangs = Hangs, wakes = Wakes, n = 0, bad = 0, worst = 0;
	while (r == KErrNone && Ms(NKern::TickCount() - t0) < StressSecs * 1000)
		{
		TInt k = n & 1;
		volatile TUint32* buf = (volatile TUint32*)chunk->LinearAddress() + 0x400 * k;
		TUint32 v = 0x5e000000 | (n & 0xffffff), f = 0, s = NKern::TickCount();
		TUint32 dw = MemWrite(KStressIb, KAdrenoVaStart, v);
		dw += LoadCalls(KStressIb + dw);
		Barrier();
		if ((r = Adreno_Wake()) == KErrNone)
			r = Adreno_Submit(as[k], G(KIbs + 4 * KStressIb), dw, f);
		if (r == KErrNotReady && Adreno_Running())
			{
			r = KErrNone;										// recovering, or a slumber came between: again
			NKern::Sleep(NKern::TimerTicks(10));
			continue;
			}
		if (r == KErrOverflow || r == KErrInUse)
			{
			r = KErrNone;
			NKern::Sleep(1);
			continue;
			}
		while (r == KErrNone && !Adreno_Retired(f) && Ms(NKern::TickCount() - s) < 3000)
			NKern::Sleep(1);
		TUint32 ms = Ms(NKern::TickCount() - s);
		worst = ms > worst ? ms : worst;
		++n;
		if (r != KErrNone || !Adreno_Retired(f) || buf[0] != v)
			{
			if (++bad <= 4)
				Kern::Printf("[adreno] stress: submit %d: %d, fence %d %s, %08x (want %08x)", n, r, f,
					Adreno_Retired(f) ? "retired" : "NOT retired", buf[0], v);
			if (!Adreno_Retired(f))
				break;											// the GPU is gone: keep the buffers
			}
		if (Ms(NKern::TickCount() - last) >= 60000)
			{
			last = NKern::TickCount();
			Kern::Printf("[adreno] stress: %d s, %d submits, %d bad, worst %d ms, hangs +%d, wakes +%d",
				Ms(last - t0) / 1000, n, bad, worst, Hangs - hangs, Wakes - wakes);
			}
		}
	Kern::Printf("[adreno] stress done: %d s, %d submits, %d bad, worst %d ms, hangs +%d (last recovery %d ms), wakes +%d "
		"-> %s (%d)", Ms(NKern::TickCount() - t0) / 1000, n, bad, worst, Hangs - hangs, RecoverMs, Wakes - wakes,
		r == KErrNone && n && !bad && Hangs == hangs ? "PASS" : "FAIL", r);
	if (Adreno_Retired(LastFence))
		{
		Adreno_AddrSpaceDestroy(as[0]);
		Adreno_AddrSpaceDestroy(as[1]);
		NKern::ThreadEnterCS();
		if (chunk)
			{
			chunk->Close(NULL);
			Epoc::FreePhysicalRam(phys, 0x2000);
			}
		NKern::ThreadLeaveCS();
		}
	StressOn = 0;
	return KErrNone;
	}

static void Stress(TUint32 aSecs, TUint32 aLoad)
	{
	if (!Adreno_Running() || !aSecs)
		{
		A64Mon_Say("gpu stress SECS: the CP must run (gpu cp), SECS > 0");
		return;
		}
	if (__e32_atomic_swp_ord32(&StressOn, 1))
		{
		A64Mon_Say("gpu stress: one runs already (its result goes to the log)");
		return;
		}
	StressSecs = aSecs;
	StressLoad = aLoad > KLoadMaxCalls ? KLoadMaxCalls : aLoad;
	if (StressLoad)
		LoadIb2();
	SThreadCreateInfo info;
	info.iType = EThreadSupervisor;
	info.iFunction = StressThread;
	info.iPtr = NULL;
	info.iSupervisorStack = NULL;
	info.iSupervisorStackSize = 0;
	info.iInitialThreadPriority = 24;
	info.iName.Set(_L("GpuStress"));
	info.iTotalSize = sizeof(info);
	TInt r = Kern::ThreadCreate(info);							// the monitor line runs in a critical section
	if (r == KErrNone)
		Kern::ThreadResume(*(DThread*)info.iHandle);
	else
		StressOn = 0;
	A64Mon_Say("gpu stress %d s, load %d -> %d: progress each minute and the verdict in the log ([adreno] stress)", aSecs,
		StressLoad, r);
	}

static void IdleCmd(TInt aArgc, const TPtrC8* aArg, const TUint64* aNum)
	{
	if (aArgc >= 3 && Eq(aArg[2], "on"))
		{
		IdleMs = aArgc >= 4 && aNum[3] >= 100 ? (TUint32)aNum[3] : 500;
		NKern::FMWait(&RingLock);
		if (Cp == ECpRunning)
			ArmLocked();										// collapses after IdleMs even with no submit
		NKern::FMSignal(&RingLock);
		}
	else if (aArgc >= 3 && Eq(aArg[2], "off"))
		{
		IdleMs = 0;
		TInt r = Adreno_Wake();
		if (r != KErrNone)
			A64Mon_Say("gpu idle off: wake -> %d", r);
		}
	A64Mon_Say("gpu idle: collapse %s after %d ms idle (default off; gpu idle on [MS] | off); cp %d, slumbers %d, "
		"wakes %d", IdleMs ? "on" : "off", IdleMs, Cp, Slumbers, Wakes);
	}

void Adreno_Monitor(TInt aArgc, const TPtrC8* aArg, const TUint64* aNum, const TNeoGpuFw* aFw, TBool aGxOn)
	{
	if (Eq(aArg[1], "cp"))
		{
		if (!aGxOn || !aFw)
			{
			A64Mon_Say("gpu cp: GX is not on (GPUINIT first: phone.py sh gpuinit)");
			return;
			}
		TInt r = Adreno_Init(*aFw, aArgc >= 3 && Eq(aArg[2], "secvid"));
		A64Mon_Say("gpu cp -> %d", r);
		Adreno_Status();
		}
	else if (Eq(aArg[1], "selftest"))
		SelfTest(aArgc >= 3 && Eq(aArg[2], "cpu"));
	else if (Eq(aArg[1], "hang"))
		HangTest();
	else if (Eq(aArg[1], "stress"))
		Stress(aArgc >= 3 ? (TUint32)aNum[2] : 0, aArgc < 4 || !Eq(aArg[3], "load") ? 0 : aArgc >= 5 ? (TUint32)aNum[4] :
			64);
	else if (Eq(aArg[1], "idle"))
		IdleCmd(aArgc, aArg, aNum);
	else
		A64Mon_Say("gpu [cp [secvid] | selftest [cpu] | hang | stress SECS [load [N]] | idle [on [MS] | off] | freq | "
			"dcvs [on | off | fix N | bw on|off]]");
	}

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
// shortcut: one ring, no preemption, no hang detection or recovery (GX5); GX stays on (OOB GPU_SET held, GX1).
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
	ERbbmGbifHalt = 0x5000058, EVbifQos = 0x5000040, EHangIntCntl = 0x500007c, EIntClear = 0x50000dc,
	EIntMask = 0x50000e0, EClockCntl = 0x50002b8, EIntStatus = 0x5000804, ERbbmStatus = 0x5000840,
	ERbbmStatus3 = 0x500084c, EPerfCntl = 0x5001400, EBusyMasked = 0x500142c, ERbbmNcMode = 0x50014d0,
	ERbBase = 0x5002000, ERbCntl = 0x5002008, ERptrAddr = 0x5002010, ERptr = 0x5002018, EWptr = 0x500201c,
	ESqeCntl = 0x5002020, ECpHwFault = 0x5002084, ECpIntStatus = 0x500208c, ECpProtStatus = 0x5002090,
	ESqeBase = 0x50020c0, EProtCntl = 0x500213c, EProt0 = 0x5002140, ERoq1 = 0x5002304, ERoq2 = 0x5002308,
	EMemPool = 0x500230c, ECpPerfSel0 = 0x5002340, EIb1Base = 0x50024a0, EIb1Rem = 0x50024a8, ECpAhbCntl = 0x5002634,
	EUcheMode = 0x5003804, EUcheWriteRangeMax = 0x5003814, EUcheWriteThru = 0x500381c, EUcheTrapBase = 0x5003824,
	EUcheGmemMin = 0x500382c, EUcheGmemMax = 0x5003834, EUcheWays = 0x500385c, EUcheFilter = 0x5003860,
	EUcheClientPf = 0x5003864, EGbifHalt = 0x500f114, ERbNcMode = 0x5023820, EPcDbgEco = 0x5027800,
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
enum { EMemFence = 0, EMemTtbr0 = 2, EMemTtbr0Seq = 4 };		// memptrs words
const TUint32 KRingDw = KRingSize / 4;
const TInt KSmmuUnit = 1, KGpuCb = 0;						// the Adreno SMMU; bank 0, which CP_SMMU_TABLE_UPDATE names
const TUint32 KZapPas = 13, KZapPhys = 0x97a15000, KZapSize = 0x2000;	// DTB gpu@97a15000 (no-map)

static volatile TUint32& R(TUint32 aPhys) { return *(volatile TUint32*)A64_Io(aPhys); }
static void W64(TUint32 aPhys, TUint64 aVal) { R(aPhys) = (TUint32)aVal; R(aPhys + 4) = (TUint32)(aVal >> 32); }
static void Barrier() { __asm__ __volatile__("dsb sy" ::: "memory"); }
static TUint64 G(TUint32 aOff) { return KGlobal + KGlobalIova + aOff; }	// a global block offset's GPU address

struct SAdrenoAs { SSmmuPt* iPt; TUint32 iLastFence; };

enum TCpState { ECpOff, ECpStarting, ECpZapRefused, ECpRunning, ECpFailed };
static TCpState Cp;
static const char* CpWhat = "";
static TInt CpErr, ZapErr = 1, ApertureAvail = -99, ApertureErr = 1;	// 1: not tried
static TBool ZapLoaded, CpuSwitch, Bound, Attached;		// Attached: bank 0 is the GPU's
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
TBool Adreno_Running() { return Cp == ECpRunning; }

// ---- interrupts: the RBBM (retire, errors) and the GPU's SMMU context bank (faults), both to one DFC
static volatile TUint32 IrqBits, Irqs, ErrIrqs, CpIntStatus, CpHwFault, CpProtStatus;
static volatile TUint32 Faults, FaultFsr, FaultFsynr, FaultSid;
static volatile TUint64 FaultFar;
static TUint32 Printed;
static void (*Hook)(TAny*);
static TAny* HookPtr;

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

static void GpuIsr(TAny*)
	{
	for (TInt i = 0; i < 1000 && R(EAoFenceCtrl); ++i)
		{}														// Linux: the AHB fence open (100 us) before RBBM reads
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

static TUint32 Space() { return (Blk[KShadow / 4] - Wptr - 1) & (KRingDw - 1); }	// the CP's last WHERE_AM_I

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
	for (TUint32 i = 0; i < (aFw.iSqe.iLen - 4) / 4; ++i)
		Blk[KSqe / 4 + i] = sqe[1 + i];
	Barrier();
	if ((r = Smmu_PtNew(GlobalPt, 0)) != KErrNone || (r = Smmu_PtNew(NullPt, KAdrenoVaStart)) != KErrNone)
		return r;
	struct { TUint32 iOff, iSize, iFlags; } const maps[] = { { KRing, KRingSize, ESmmuPtReadOnly },
		{ KMemptrs, 0x1000, 0 }, { KShadow, 0x1000, ESmmuPtPrivileged }, { KIbs, 0x1000, ESmmuPtReadOnly },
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
	Dfc.SetDfcQ(Kern::DfcQue0());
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
	if (Cp == ECpRunning)
		return KErrNone;
	if (Cp == ECpStarting || Cp == ECpFailed)
		return Cp == ECpFailed ? CpErr : KErrInUse;				// a failed start stays failed until GX5's recovery
	TInt r;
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
	NKern::FMSignal(&RingLock);
	return KErrNone;
	}

// ---- the monitor: "gpu cp [secvid]", "gpu selftest [cpu]" (each line < 256 bytes)
static TBool Eq(const TPtrC8& aWord, const char* aLit)
	{
	TInt n = 0;
	while (aLit[n])
		++n;
	return aWord.Length() == n && memcompare(aWord.Ptr(), n, (const TUint8*)aLit, n) == 0;
	}

void Adreno_Status()
	{
	static const char* const KCp[] = { "off", "starting", "zap refused", "running", "failed" };
	A64Mon_Say("adreno: cp %s %d %s; sqe %x; aperture scm %d -> %d; zap %d; %s switch; seq %d retired %d; irqs %d "
		"(errors %d) smmu faults %d; fence drops %d", KCp[Cp], CpErr, CpWhat, SqeVersion, ApertureAvail, ApertureErr,
		ZapErr, CpuSwitch ? "cpu" : "cp", Seqno, RetiredFence, Irqs, ErrIrqs, Faults, FenceDrops);
	if (Attached)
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
	if (Cp != ECpRunning)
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
		idle ? "" : "; the GPU is stuck: buffers kept, no recovery before GX5 (reboot)");
	}

void Adreno_Monitor(TInt aArgc, const TPtrC8* aArg, const TNeoGpuFw* aFw, TBool aGxOn)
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
	else
		A64Mon_Say("gpu [cp [secvid] | selftest [cpu]]");
	}

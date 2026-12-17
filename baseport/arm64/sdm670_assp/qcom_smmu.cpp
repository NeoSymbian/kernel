// SPDX-License-Identifier: Apache-2.0
//
// qcom_smmu.cpp -- the apps SMMU (DTB iommu@15000000, "qcom,sdm670-smmu-500", Arm MMU-500). Two kinds of context bank:
// - one that maps IOVA == PA, for a device whose streams fault today (unmatched streams fault: sCR0.USFCFG = 1).
//   Telephony C5b: IPA (streams 0x720/0x722) reaches our rings, SMEM item 497 and IMEM through it.
// - translating contexts (Smmu_Attach, Venus VN3): their own stage-1 table, 4 KB pages mapped one buffer at a time.
// The hypervisor lets us write the stream-match registers (the monitor's "smmu probe", I0), but it only routes exact
// matches (mask 0): a masked match was ignored, and IPA's reads faulted elsewhere (C5b).
// Written from the Arm SMMUv2 architecture (register map, AArch64 context format, VMSAv8-64 descriptors); the
// sequence follows Linux arm-smmu.c (context bank, then S2CR, then SMR).
// GX1: a second instance, the Adreno SMMU (DTB iommu@5040000, "qcom,adreno-smmu", SMMUv2): unit 1 of Smmu_Attach,
// for the GMU's stream 5. Same register map; no ACTLR write there (Linux's ACTLR table is MMU-500-only).
// GX2: the GPU's own context there (Smmu_AttachSplit: TTBR1 global, TTBR0 per address space) over page tables its
// driver owns (Smmu_Pt*, qcom_adreno.cpp). Its registers read here: IDR0-2, the SMRs and S2CRs (ABL never powers the
// GPU, so the unit is at reset: GX1's Smmu_Enable sets it up), and bank 0's SCTLR/FSR/FAR/TTBR0.
// shortcut: the identity context uses 1 GB blocks over the low 4 GB (its devices see all of RAM).
#include <kernel/kern_priv.h>
#include <platform.h>
#include "board.h"
#include "qcom_smmu.h"

const TInt KUnits = 2;
static const TUint32 KBase[KUnits] = { 0x15000000, 0x05040000 };	// apps (MMU-500), Adreno
// GR0
enum { ECr0 = 0x000, EIdr0 = 0x020, EIdr1 = 0x024, EIdr2 = 0x028, ETlbiAllNsnh = 0x068, ETlbGSync = 0x070,
	ETlbGStatus = 0x074, ESmr = 0x800, ES2cr = 0xc00 };
// GR1 (one page up)
enum { ECbar = 0x000, ECba2r = 0x800 };
// a context bank
enum { ESctlr = 0x000, EActlr = 0x004, ETcr2 = 0x010, ETtbr0 = 0x020, ETtbr1 = 0x028, ETcr = 0x030, EContextIdr = 0x034,
	EMair0 = 0x038, EMair1 = 0x03c, EFsr = 0x058, EFar = 0x060, EFsynr0 = 0x068, ETlbiVa = 0x600, ETlbiAll = 0x618,
	ETlbSync = 0x7f0, ETlbStatus = 0x7f4 };
// descriptors: valid, AttrIndx 0 (MAIR attr 0: normal non-cacheable), AP 01 (read/write at any level), SH 10 (outer),
// AF (bit 10); a block has bit 1 clear, a level-3 page and a table have it set
const TUint64 KBlock = 1 | (1ull << 6) | (2ull << 8) | (1ull << 10), KPage = KBlock | 2, KTable = 3;

struct SUnit { TUint32 iPage, iNumPage; TInt iSmrs, iCbs; };
static SUnit Unit[KUnits];
static TInt Cb = -1;											// the identity context's bank
static volatile TUint64* Table;
static TPhysAddr Tbl;
static NFastMutex SmrLock;										// the stream-match scan and its writes

// translating contexts (Smmu_Attach): the bank, the level-0 table (then level 1 and four level-2 tables, contiguous),
// and the level-3 tables, made as mappings need them (one per 2 MB of the low 4 GB)
const TInt KMaxCtx = 3, KL3s = 2048;
struct SCtx { TInt iCb; TPhysAddr iTbl; volatile TUint64* iL0; volatile TUint64* iL3[KL3s]; TUint32 iStreams[4];
	TInt iNum, iUnit; };
static SCtx Ctx[KMaxCtx] = { { -1 }, { -1 }, { -1 } };

static volatile TUint32& G0(TUint32 aOff, TInt aU = 0) { return *(volatile TUint32*)A64_Io(KBase[aU] + aOff); }
static volatile TUint32& G1(TUint32 aOff, TInt aU = 0)
	{
	return *(volatile TUint32*)A64_Io(KBase[aU] + Unit[aU].iPage + aOff);
	}
static volatile TUint32& C(TInt aCb, TUint32 aOff, TInt aU = 0)
	{
	const SUnit& u = Unit[aU];
	return *(volatile TUint32*)A64_Io(KBase[aU] + u.iNumPage * u.iPage + aCb * u.iPage + aOff);
	}

static void Dsb() { __asm__ __volatile__("dsb sy" ::: "memory"); }	// table writes land before the SMMU walks

static void Wait(volatile TUint32& aStatus)
	{
	for (TInt i = 0; (aStatus & 1) && i < 100000; ++i)
		Kern::NanoWait(1000);
	}

static void Geometry(TInt aU = 0)
	{
	TUint32 idr0 = G0(EIdr0, aU), idr1 = G0(EIdr1, aU);
	SUnit& u = Unit[aU];
	u.iPage = (idr1 >> 31) ? 0x10000 : 0x1000;
	u.iNumPage = 1u << (((idr1 >> 28) & 7) + 1);
	u.iSmrs = idr0 & 0xff;
	u.iCbs = idr1 & 0xff;
	}

// the Adreno SMMU's register space is 64 KB (DTB): banks the IDRs place past it would land in the GMU's registers
static TBool Fits(TInt aU) { return aU == 0 || (2 * Unit[aU].iNumPage * Unit[aU].iPage <= 0x10000 && Unit[aU].iSmrs); }

// aPages zeroed pages of physically contiguous RAM, mapped non-cacheable (the walks are non-cacheable too)
// (aChunk: the mapping, for a caller that frees the tables again)
static TInt Tables(TInt aPages, TPhysAddr& aPhys, volatile TUint64*& aLin, DPlatChunkHw** aChunk = NULL)
	{
	NKern::ThreadEnterCS();
	TInt r = Epoc::AllocPhysicalRam(aPages << 12, aPhys);
	DPlatChunkHw* chunk = NULL;
	if (r == KErrNone && (r = DPlatChunkHw::New(chunk, aPhys, aPages << 12, EMapAttrSupRw | EMapAttrBufferedNC)) != KErrNone)
		Epoc::FreePhysicalRam(aPhys, aPages << 12);
	NKern::ThreadLeaveCS();
	if (r != KErrNone)
		return r;
	if (aChunk)
		*aChunk = chunk;
	aLin = (volatile TUint64*)chunk->LinearAddress();
	for (TInt i = 0; i < aPages * 512; ++i)
		aLin[i] = 0;
	Dsb();
	return KErrNone;
	}

// the bank: AArch64 format, stage 1 with stage 2 bypassed (the hypervisor nests its own stage 2), programmed as
// Linux's working context for IPA on this phone (C5b, read live from C1): T0SZ 16, so the walk starts at level 0 with
// a table descriptor. A level-1-start table (T0SZ 32, 1 GB blocks at the top) faulted at level 0.
static void Program(TInt aCb, TPhysAddr aTtbr, TInt aU = 0)
	{
	G1(ECba2r + 4 * aCb, aU) = 1;								// VA64
	G1(ECbar + 4 * aCb, aU) = (0xfu << 12) | (1u << 16) | (3u << 8);	// TYPE S1 + S2 bypass, BPSHCFG NSH, MEMATTR WB (weakest)
	C(aCb, ESctlr, aU) = 0;
	if (aU == 0)
		C(aCb, EActlr) = 1;										// Linux's (MMU-500 next-page prefetch off)
	C(aCb, ETcr2, aU) = 0x00038075;								// Linux's: PASize 48 bits, 16-bit ASID, SEP upstream
	*(volatile TUint64*)&C(aCb, ETtbr0, aU) = aTtbr;			// ASID 0
	C(aCb, ETcr, aU) = 16 | (1u << 23);							// T0SZ 16, 4 KB granule, walks NC, EPD1 (no TTBR1)
	C(aCb, EMair0, aU) = 0xf404ff44;							// Linux's: attr0 normal non-cacheable (ours), WB, device
	C(aCb, EMair1, aU) = 0;
	C(aCb, EFsr, aU) = 0xffffffff;								// clear stale faults
	C(aCb, ETlbiAll, aU) = 0;
	C(aCb, ETlbSync, aU) = 0;
	Wait(C(aCb, ETlbStatus, aU));
	C(aCb, ESctlr, aU) = 1 | (1u << 1) | (1u << 2) | (1u << 5);	// M, TRE, AFE, CFRE (status, no IRQ)
	__e32_memory_barrier();
	}

// the highest bank nobody routes to, not enabled and not one of ours; -1 if none
static TInt FreeBank(TInt aU = 0)
	{
	TUint64 used = 0;
	for (TInt n = 0; n < Unit[aU].iSmrs; ++n)
		{
		TUint32 s2cr = G0(ES2cr + 4 * n, aU);
		if ((G0(ESmr + 4 * n, aU) >> 31) && ((s2cr >> 16) & 3) == 0)
			used |= 1ull << (s2cr & 0x3f);
		}
	for (TInt i = 0; i < KMaxCtx; ++i)
		if (Ctx[i].iCb >= 0 && Ctx[i].iUnit == aU)
			used |= 1ull << Ctx[i].iCb;
	if (Cb >= 0 && aU == 0)
		used |= 1ull << Cb;
	for (TInt cb = Unit[aU].iCbs - 1; cb >= 0; --cb)
		if (!(used >> cb & 1) && !(C(cb, ESctlr, aU) & 1))
			return cb;
	return -1;
	}

// streams aId under aMask through bank aCb: the SMR it took (or already had: a retry), KErrInUse if another match
// covers them, KErrOverflow if no SMR is free. aWrite EFalse only checks.
static TInt Route(TUint32 aId, TUint32 aMask, TInt aCb, TBool aWrite, TInt aU = 0)
	{
	NKern::FMWait(&SmrLock);
	TInt freeSmr = KErrOverflow, r = KErrNone;
	for (TInt n = 0; n < Unit[aU].iSmrs && r == KErrNone; ++n)
		{
		TUint32 smr = G0(ESmr + 4 * n, aU);
		if (!(smr >> 31))
			{
			freeSmr = n;										// the last free one
			continue;
			}
		TUint32 id = smr & 0x7fff, mask = (smr >> 16) & 0x7fff, s2cr = G0(ES2cr + 4 * n, aU);
		if (aCb >= 0 && id == aId && mask == aMask && (s2cr & 0xff) == (TUint32)aCb)
			r = n + 1;											// ours already
		else if (!((id ^ aId) & ~(mask | aMask) & 0x7fff))
			r = KErrInUse;										// someone already routes these streams
		}
	if (r > 0)
		r -= 1;
	else if (r == KErrNone && (r = freeSmr) >= 0 && aWrite)
		{
		G0(ES2cr + 4 * freeSmr, aU) = (TUint32)aCb;				// translate through aCb, then SMR valid last
		G0(ESmr + 4 * freeSmr, aU) = (1u << 31) | ((aMask & 0x7fff) << 16) | (aId & 0x7fff);
		G0(ETlbiAllNsnh, aU) = 0;
		G0(ETlbGSync, aU) = 0;
		Wait(G0(ETlbGStatus, aU));
		}
	NKern::FMSignal(&SmrLock);
	return r;
	}

// the identity context: level 0 -> level 1 of four 1 GB blocks (IOVA == PA for the low 4 GB)
static TInt BankSetup()
	{
	volatile TUint64* l0;
	TInt r = Tables(2, Tbl, l0);
	if (r != KErrNone)
		return r;
	volatile TUint64* l1 = l0 + 512;
	l0[0] = (Tbl + 0x1000) | KTable;
	for (TUint64 i = 0; i < 4; ++i)
		l1[i] = (i << 30) | KBlock;
	Table = l0;
	Dsb();
	Program(Cb, Tbl);
	return KErrNone;
	}

TInt Smmu_IdentityMap(TUint32 aId, TUint32 aMask)
	{
	Geometry();
	TInt r = Route(aId, aMask, Cb, EFalse);
	if (r < 0)
		return r;												// KErrInUse or KErrOverflow, before taking a bank
	if (Cb < 0)
		{
		if ((Cb = FreeBank()) < 0)
			return KErrOverflow;
		if ((r = BankSetup()) != KErrNone)
			{
			Cb = -1;
			return r;
			}
		}
	TInt smr = Route(aId, aMask, Cb, ETrue);
	if (smr < 0)
		return smr;
	// read back: under the hypervisor a refused write would show here (C5b: GSI's reads missed our context)
	Kern::Printf("[smmu] streams %x/%x -> SMR %d, context %d: identity, table at %08x; read back smr %08x s2cr %08x "
		"cbar %08x sctlr %08x tcr %08x tcr2 %08x ttbr0 %08x; l0[0] %08x l1[2] %08x", aId, aMask, smr, Cb,
		(TUint32)Tbl, G0(ESmr + 4 * smr), G0(ES2cr + 4 * smr), G1(ECbar + 4 * Cb), C(Cb, ESctlr), C(Cb, ETcr),
		C(Cb, ETcr2), C(Cb, ETtbr0), (TUint32)Table[0], (TUint32)Table[512 + 2]);
	return KErrNone;
	}

TInt Smmu_Attach(const TUint32* aStreams, TInt aCount, TInt aUnit)
	{
	if (aCount < 1 || aCount > 4 || aUnit < 0 || aUnit >= KUnits)
		return KErrArgument;
	const TInt u = aUnit;
	Geometry(u);
	if (!Fits(u))
		return KErrNotSupported;
	for (TInt i = 0; i < KMaxCtx; ++i)							// a retry: the same streams have a context already
		if (Ctx[i].iCb >= 0 && Ctx[i].iUnit == u && Ctx[i].iNum == aCount && !memcompare((const TUint8*)Ctx[i].iStreams, aCount * 4,
			(const TUint8*)aStreams, aCount * 4))
			return i;
	TInt c = 0;
	while (c < KMaxCtx && Ctx[c].iCb >= 0)
		++c;
	if (c == KMaxCtx)
		return KErrOverflow;
	for (TInt i = 0; i < aCount; ++i)
		{
		TInt r = Route(aStreams[i], 0, -1, EFalse, u);
		if (r < 0)
			{
			Kern::Printf("[smmu] attach: stream %x -> %d (taken, or no free SMR)", aStreams[i], r);
			return r;
			}
		}
	SCtx& x = Ctx[c];
	TInt r = Tables(6, x.iTbl, x.iL0);							// level 0, level 1, level 2 for each GB
	if (r != KErrNone)
		return r;
	x.iL0[0] = (x.iTbl + 0x1000) | KTable;
	for (TInt i = 0; i < 4; ++i)
		x.iL0[512 + i] = (x.iTbl + 0x2000 + 0x1000 * i) | KTable;
	Dsb();
	TInt cb = FreeBank(u);
	if (cb < 0)
		return KErrOverflow;									// shortcut: the tables stay allocated (boot-time only)
	Program(cb, x.iTbl, u);
	x.iCb = cb;
	x.iNum = aCount;
	x.iUnit = u;
	TInt smr[4];
	for (TInt i = 0; i < aCount; ++i)
		{
		x.iStreams[i] = aStreams[i];
		if ((smr[i] = Route(aStreams[i], 0, cb, ETrue, u)) < 0)
			return smr[i];
		}
	Kern::Printf("[smmu] context %d (bank %d, table %08x): %d streams from %x, SMR %d..%d; smr %08x s2cr %08x sctlr %08x%s",
		c, cb, (TUint32)x.iTbl, aCount, aStreams[0], smr[0], smr[aCount - 1], G0(ESmr + 4 * smr[0], u),
		G0(ES2cr + 4 * smr[0], u), C(cb, ESctlr, u), u ? " (adreno)" : "");
	return c;
	}

static TBool Valid(TInt aCtx, TUint32 aIova, TUint32 aSize)
	{
	return aCtx >= 0 && aCtx < KMaxCtx && Ctx[aCtx].iCb >= 0 && !(aIova & 0xfff) && !(aSize & 0xfff) && aSize
		&& aIova + aSize - 1 >= aIova;
	}

TInt Smmu_Map(TInt aCtx, TUint32 aIova, TPhysAddr aPhys, TUint32 aSize)
	{
	if (!Valid(aCtx, aIova, aSize) || (aPhys & 0xfff))
		return KErrArgument;
	SCtx& x = Ctx[aCtx];
	for (TUint32 o = 0; o < aSize; o += 0x1000)					// nothing mapped there yet (an allocator bug otherwise)
		{
		volatile TUint64* l3 = x.iL3[(aIova + o) >> 21];
		if (l3 && (l3[((aIova + o) >> 12) & 511] & 1))
			return KErrAlreadyExists;
		}
	for (TUint32 o = 0; o < aSize; o += 0x1000)
		{
		TUint32 va = aIova + o;
		volatile TUint64*& l3 = x.iL3[va >> 21];
		if (!l3)
			{
			TPhysAddr p;
			TInt r = Tables(1, p, l3);
			if (r != KErrNone)
				{
				Smmu_Unmap(aCtx, aIova, o);
				return r;
				}
			x.iL0[1024 + (va >> 21)] = p | KTable;				// the level-2 tables follow level 1, 512 entries each
			}
		l3[(va >> 12) & 511] = (aPhys + o) | KPage;
		}
	Dsb();														// new entries only: invalid ones are never cached
	return KErrNone;
	}

void Smmu_Unmap(TInt aCtx, TUint32 aIova, TUint32 aSize)
	{
	if (!aSize || !Valid(aCtx, aIova, aSize))
		return;
	SCtx& x = Ctx[aCtx];
	for (TUint32 o = 0; o < aSize; o += 0x1000)
		if (volatile TUint64* l3 = x.iL3[(aIova + o) >> 21])
			l3[((aIova + o) >> 12) & 511] = 0;
	Dsb();
	if (aSize > 64 * 0x1000)
		C(x.iCb, ETlbiAll, x.iUnit) = 0;
	else
		for (TUint32 o = 0; o < aSize; o += 0x1000)
			*(volatile TUint64*)&C(x.iCb, ETlbiVa, x.iUnit) = (aIova + o) >> 12;	// ASID 0
	C(x.iCb, ETlbSync, x.iUnit) = 0;
	Wait(C(x.iCb, ETlbStatus, x.iUnit));
	}

void Smmu_GlobalFault(TUint32& aGfsr, TUint64& aGfar, TUint32& aGfsynr0)
	{
	aGfsr = G0(0x048);
	aGfar = *(volatile TUint64*)&G0(0x040);
	aGfsynr0 = G0(0x050);
	}

static TInt Fault(TInt aCb, TUint32& aFsr, TUint64& aFar, TUint32& aFsynr, TInt aU = 0)
	{
	if (aCb < 0)
		return KErrNotReady;
	aFsr = C(aCb, EFsr, aU);
	aFar = *(volatile TUint64*)&C(aCb, EFar, aU);
	aFsynr = C(aCb, EFsynr0, aU);
	return KErrNone;
	}

TInt Smmu_Fault(TUint32& aFsr, TUint64& aFar, TUint32& aFsynr) { return Fault(Cb, aFsr, aFar, aFsynr); }

TInt Smmu_CtxFault(TInt aCtx, TUint32& aFsr, TUint64& aFar, TUint32& aFsynr)
	{
	TBool ok = aCtx >= 0 && aCtx < KMaxCtx;
	return Fault(ok ? Ctx[aCtx].iCb : -1, aFsr, aFar, aFsynr, ok ? Ctx[aCtx].iUnit : 0);
	}

void Smmu_Ids(TInt aUnit, TUint32& aCr0, TUint32& aIdr0, TUint32& aIdr1)
	{
	aCr0 = G0(ECr0, aUnit);
	aIdr0 = G0(EIdr0, aUnit);
	aIdr1 = G0(EIdr1, aUnit);
	}

// Linux arm_smmu_device_reset's order for a unit nobody set up (sCR0.CLIENTPD: every stream bypasses and our stream
// matches would be ignored): stream matches invalid, their S2CRs bypass, banks off and their faults cleared, the TLBs
// invalidated, then CLIENTPD cleared with the other sCR0 bits kept (USFCFG 0: unmatched streams still bypass).
// A unit someone set up (CLIENTPD clear) is left alone. Returns sCR0 as it was.
TUint32 Smmu_Enable(TInt aUnit)
	{
	const TInt u = aUnit;
	Geometry(u);
	TUint32 cr0 = G0(ECr0, u);
	if (!(cr0 & 1) || !Fits(u))
		return cr0;
	NKern::FMWait(&SmrLock);
	for (TInt n = 0; n < Unit[u].iSmrs; ++n)
		{
		G0(ESmr + 4 * n, u) = 0;
		G0(ES2cr + 4 * n, u) = 1u << 16;						// TYPE bypass
		}
	for (TInt cb = 0; cb < Unit[u].iCbs; ++cb)
		{
		C(cb, ESctlr, u) = 0;
		C(cb, EFsr, u) = 0xffffffff;
		}
	G0(ETlbiAllNsnh, u) = 0;
	G0(ETlbGSync, u) = 0;
	Wait(G0(ETlbGStatus, u));
	G0(ECr0, u) = cr0 & ~1u;
	NKern::FMSignal(&SmrLock);
	__e32_memory_barrier();
	return cr0;
	}

// ---- GX2: the Adreno GPU's context (docs hardware/gpu.md section 5) and page tables its driver owns
// The bank as Linux's qcom_adreno_smmu leaves it for the GPU: TTBR1 split, the global (kernel) table in TTBR1 for the
// upper VAs, a per-address-space table in TTBR0 (switched by the CP's CP_SMMU_TABLE_UPDATE, or by the CPU), ASID 0
// everywhere (A1 = 0); SCTLR with HUPCF (later transactions go on after a fault: the GPU doesn't hang), CFRE (the
// faulting access is aborted, CFCFG 0: no stall) and CFIE (the context interrupt).
TInt Smmu_AttachSplit(TInt aUnit, TUint32 aStream, TInt aCb, TPhysAddr aTtbr0, TPhysAddr aTtbr1)
	{
	const TInt u = aUnit;
	if (u < 0 || u >= KUnits || aCb < 0)
		return KErrArgument;
	Geometry(u);
	TUint32 idr2 = G0(EIdr2, u);
	if (!Fits(u) || aCb >= Unit[u].iCbs || ((idr2 >> 8) & 0xf) < 5)	// UBS 5: a 49-bit bus, sign-extended at bit 48
		{
		Kern::Printf("[smmu] split: unit %d bank %d of %d, idr2 %08x: not supported", u, aCb, Unit[u].iCbs, idr2);
		return KErrNotSupported;
		}
	TBool ours = EFalse;
	for (TInt n = 0; n < Unit[u].iSmrs; ++n)					// the bank: no stream but ours routed there
		{
		TUint32 smr = G0(ESmr + 4 * n, u), s2cr = G0(ES2cr + 4 * n, u);
		if ((smr >> 31) && ((s2cr >> 16) & 3) == 0 && (s2cr & 0xff) == (TUint32)aCb)
			{
			if ((smr & 0x7fff) != aStream || ((smr >> 16) & 0x7fff))
				return KErrInUse;
			ours = ETrue;
			}
		}
	if (!ours && (C(aCb, ESctlr, u) & 1))
		return KErrInUse;										// someone else's live bank
	G1(ECba2r + 4 * aCb, u) = 1;								// VA64
	G1(ECbar + 4 * aCb, u) = (0xfu << 12) | (1u << 16) | (3u << 8);	// as Program
	C(aCb, ESctlr, u) = 0;
	C(aCb, ETcr2, u) = 0x00038075;								// as Program: PASize 48 bits, 16-bit ASID, SEP upstream
	*(volatile TUint64*)&C(aCb, ETtbr0, u) = aTtbr0;			// ASID 0
	*(volatile TUint64*)&C(aCb, ETtbr1, u) = aTtbr1;
	C(aCb, ETcr, u) = 16 | (16u << 16) | (2u << 30);			// T0SZ = T1SZ = 16, TG0 4 KB, TG1 4 KB, walks NC, A1 0
	C(aCb, EContextIdr, u) = 0;
	C(aCb, EMair0, u) = 0xf404ff44;
	C(aCb, EMair1, u) = 0;
	C(aCb, EFsr, u) = 0xffffffff;
	C(aCb, ETlbiAll, u) = 0;
	C(aCb, ETlbSync, u) = 0;
	Wait(C(aCb, ETlbStatus, u));
	C(aCb, ESctlr, u) = 1 | (1u << 1) | (1u << 2) | (1u << 5) | (1u << 6) | (1u << 8);	// M TRE AFE CFRE CFIE HUPCF
	__e32_memory_barrier();
	TInt smr = Route(aStream, 0, aCb, ETrue, u);
	if (smr < 0)
		{
		C(aCb, ESctlr, u) = 0;
		return smr;
		}
	Kern::Printf("[smmu] split context: unit %d stream %x -> SMR %d, bank %d; ttbr0 %08x ttbr1 %08x; sctlr %08x tcr %08x "
		"idr2 %08x", u, aStream, smr, aCb, (TUint32)aTtbr0, (TUint32)aTtbr1, C(aCb, ESctlr, u), C(aCb, ETcr, u), idr2);
	return KErrNone;
	}

static void TlbiAll(TInt aU, TInt aCb)
	{
	C(aCb, ETlbiAll, aU) = 0;
	C(aCb, ETlbSync, aU) = 0;
	Wait(C(aCb, ETlbStatus, aU));
	}

void Smmu_SetTtbr0(TInt aUnit, TInt aCb, TPhysAddr aTtbr0)
	{
	*(volatile TUint64*)&C(aCb, ETtbr0, aUnit) = aTtbr0;
	__e32_memory_barrier();
	TlbiAll(aUnit, aCb);
	}

TUint64 Smmu_Ttbr0(TInt aUnit, TInt aCb) { return *(volatile TUint64*)&C(aCb, ETtbr0, aUnit); }
void Smmu_TlbiAll(TInt aUnit, TInt aCb) { TlbiAll(aUnit, aCb); }

TUint32 Smmu_BankFault(TInt aUnit, TInt aCb, TUint64& aFar, TUint32& aFsynr0, TUint32& aSid)
	{
	TUint32 fsr = C(aCb, EFsr, aUnit);
	if (!fsr)
		return 0;
	aFar = *(volatile TUint64*)&C(aCb, EFar, aUnit);
	aFsynr0 = C(aCb, EFsynr0, aUnit);
	aSid = G1(0x400 + 4 * aCb, aUnit) & 0xffff;				// CBFRSYNRA: the faulting stream
	C(aCb, EFsr, aUnit) = fsr;									// write-one-to-clear: the line drops
	return fsr;
	}

// Caller-owned stage-1 tables over [iBase, iBase + 4 GB): level 0, level 1 and four level-2 tables contiguous (6
// pages), level-3 tables made as mappings need them (one per 2 MB), each its own mapping so it can be freed.
struct SSmmuPt { TUint64 iBase; TPhysAddr iTbl; volatile TUint64* iL0; DPlatChunkHw* iChunk; DPlatChunkHw* iL3[KL3s]; };

TInt Smmu_PtNew(SSmmuPt*& aPt, TUint64 aBase)
	{
	aPt = NULL;
	if ((aBase & 0x3fffffff) || aBase + 0x100000000ull > (1ull << 39))	// whole GBs, under level-0 entry 0
		return KErrArgument;
	NKern::ThreadEnterCS();
	SSmmuPt* p = (SSmmuPt*)Kern::AllocZ(sizeof(SSmmuPt));
	NKern::ThreadLeaveCS();
	if (!p)
		return KErrNoMemory;
	TInt r = Tables(6, p->iTbl, p->iL0, &p->iChunk);
	if (r != KErrNone)
		{
		NKern::ThreadEnterCS();
		Kern::Free(p);
		NKern::ThreadLeaveCS();
		return r;
		}
	p->iBase = aBase;
	p->iL0[0] = (p->iTbl + 0x1000) | KTable;
	for (TUint32 i = 0; i < 4; ++i)
		p->iL0[512 + (TUint32)(aBase >> 30) + i] = (p->iTbl + 0x2000 + 0x1000 * i) | KTable;
	Dsb();
	aPt = p;
	return KErrNone;
	}

TPhysAddr Smmu_PtRoot(const SSmmuPt* aPt) { return aPt->iTbl; }

static void FreeChunk(DPlatChunkHw* aChunk)
	{
	TPhysAddr phys = aChunk->PhysicalAddress();
	TInt size = aChunk->iSize;
	aChunk->Close(NULL);
	Epoc::FreePhysicalRam(phys, size);
	}

void Smmu_PtFree(SSmmuPt* aPt)
	{
	if (!aPt)
		return;
	NKern::ThreadEnterCS();
	for (TInt i = 0; i < KL3s; ++i)
		if (aPt->iL3[i])
			FreeChunk(aPt->iL3[i]);
	FreeChunk(aPt->iChunk);
	Kern::Free(aPt);
	NKern::ThreadLeaveCS();
	}

static TBool PtRange(const SSmmuPt* aPt, TUint64 aVa, TUint32 aSize)
	{
	return aPt && !(aVa & 0xfff) && !(aSize & 0xfff) && aSize && aVa >= aPt->iBase
		&& aVa - aPt->iBase + aSize <= 0x100000000ull;
	}

static volatile TUint64* PtL3(const SSmmuPt* aPt, TUint32 aIndex)	// aIndex: the page's number from iBase
	{
	DPlatChunkHw* c = aPt->iL3[aIndex >> 9];
	return c ? (volatile TUint64*)c->LinearAddress() + (aIndex & 511) : NULL;
	}

TInt Smmu_PtMap(SSmmuPt* aPt, TUint64 aVa, TPhysAddr aPhys, TUint32 aSize, TUint32 aFlags)
	{
	if (!PtRange(aPt, aVa, aSize) || (aPhys & 0xfff))
		return KErrArgument;
	TUint32 first = (TUint32)((aVa - aPt->iBase) >> 12), n = aSize >> 12;
	for (TUint32 i = 0; i < n; ++i)
		if (volatile TUint64* e = PtL3(aPt, first + i))
			if (*e & 1)
				return KErrAlreadyExists;
	TUint64 attr = KPage | (aFlags & ESmmuPtReadOnly ? 1ull << 7 : 0) | (aFlags & ESmmuPtNotGlobal ? 1ull << 11 : 0);
	if (aFlags & ESmmuPtPrivileged)
		attr &= ~(1ull << 6);									// AP[1] clear: privileged accesses only
	for (TUint32 i = 0; i < n; ++i)
		{
		TUint32 idx = first + i;
		if (!aPt->iL3[idx >> 9])
			{
			TPhysAddr p;
			volatile TUint64* lin;
			TInt r = Tables(1, p, lin, &aPt->iL3[idx >> 9]);
			if (r != KErrNone)
				{
				Smmu_PtUnmap(aPt, aVa, i << 12);
				return r;
				}
			aPt->iL0[1024 + (idx >> 9)] = p | KTable;			// the four level-2 tables follow level 1, in VA order
			}
		*PtL3(aPt, idx) = (aPhys + ((TUint64)i << 12)) | attr;
		}
	Dsb();														// new entries only: invalid ones are never cached
	return KErrNone;
	}

void Smmu_PtUnmap(SSmmuPt* aPt, TUint64 aVa, TUint32 aSize)
	{
	if (!PtRange(aPt, aVa, aSize))
		return;
	TUint32 first = (TUint32)((aVa - aPt->iBase) >> 12);
	for (TUint32 i = 0; i < aSize >> 12; ++i)
		if (volatile TUint64* e = PtL3(aPt, first + i))
			*e = 0;
	Dsb();
	}

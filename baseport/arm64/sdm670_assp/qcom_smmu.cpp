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
// shortcut: the identity context uses 1 GB blocks over the low 4 GB (its devices see all of RAM).
#include <kernel/kern_priv.h>
#include <platform.h>
#include "board.h"
#include "qcom_smmu.h"

const TUint32 KSmmu = 0x15000000;
// GR0
enum { ECr0 = 0x000, EIdr0 = 0x020, EIdr1 = 0x024, ETlbiAllNsnh = 0x068, ETlbGSync = 0x070, ETlbGStatus = 0x074,
	ESmr = 0x800, ES2cr = 0xc00 };
// GR1 (one page up)
enum { ECbar = 0x000, ECba2r = 0x800 };
// a context bank
enum { ESctlr = 0x000, EActlr = 0x004, ETcr2 = 0x010, ETtbr0 = 0x020, ETcr = 0x030, EMair0 = 0x038, EMair1 = 0x03c,
	EFsr = 0x058, EFar = 0x060, EFsynr0 = 0x068, ETlbiVa = 0x600, ETlbiAll = 0x618, ETlbSync = 0x7f0,
	ETlbStatus = 0x7f4 };
// descriptors: valid, AttrIndx 0 (MAIR attr 0: normal non-cacheable), AP 01 (read/write at any level), SH 10 (outer),
// AF (bit 10); a block has bit 1 clear, a level-3 page and a table have it set
const TUint64 KBlock = 1 | (1ull << 6) | (2ull << 8) | (1ull << 10), KPage = KBlock | 2, KTable = 3;

static TUint32 Page, NumPage;
static TInt Smrs, Cbs;
static TInt Cb = -1;											// the identity context's bank
static volatile TUint64* Table;
static TPhysAddr Tbl;
static NFastMutex SmrLock;										// the stream-match scan and its writes

// translating contexts (Smmu_Attach): the bank, the level-0 table (then level 1 and four level-2 tables, contiguous),
// and the level-3 tables, made as mappings need them (one per 2 MB of the low 4 GB)
const TInt KMaxCtx = 2, KL3s = 2048;
struct SCtx { TInt iCb; TPhysAddr iTbl; volatile TUint64* iL0; volatile TUint64* iL3[KL3s]; TUint32 iStreams[4];
	TInt iNum; };
static SCtx Ctx[KMaxCtx] = { { -1 }, { -1 } };

static volatile TUint32& G0(TUint32 aOff) { return *(volatile TUint32*)A64_Io(KSmmu + aOff); }
static volatile TUint32& G1(TUint32 aOff) { return *(volatile TUint32*)A64_Io(KSmmu + Page + aOff); }
static volatile TUint32& C(TInt aCb, TUint32 aOff)
	{
	return *(volatile TUint32*)A64_Io(KSmmu + NumPage * Page + aCb * Page + aOff);
	}

static void Dsb() { __asm__ __volatile__("dsb sy" ::: "memory"); }	// table writes land before the SMMU walks

static void Wait(volatile TUint32& aStatus)
	{
	for (TInt i = 0; (aStatus & 1) && i < 100000; ++i)
		Kern::NanoWait(1000);
	}

static void Geometry()
	{
	TUint32 idr0 = G0(EIdr0), idr1 = G0(EIdr1);
	Page = (idr1 >> 31) ? 0x10000 : 0x1000;
	NumPage = 1u << (((idr1 >> 28) & 7) + 1);
	Smrs = idr0 & 0xff;
	Cbs = idr1 & 0xff;
	}

// aPages zeroed pages of physically contiguous RAM, mapped non-cacheable (the walks are non-cacheable too)
static TInt Tables(TInt aPages, TPhysAddr& aPhys, volatile TUint64*& aLin)
	{
	NKern::ThreadEnterCS();
	TInt r = Epoc::AllocPhysicalRam(aPages << 12, aPhys);
	DPlatChunkHw* chunk = NULL;
	if (r == KErrNone && (r = DPlatChunkHw::New(chunk, aPhys, aPages << 12, EMapAttrSupRw | EMapAttrBufferedNC)) != KErrNone)
		Epoc::FreePhysicalRam(aPhys, aPages << 12);
	NKern::ThreadLeaveCS();
	if (r != KErrNone)
		return r;
	aLin = (volatile TUint64*)chunk->LinearAddress();
	for (TInt i = 0; i < aPages * 512; ++i)
		aLin[i] = 0;
	Dsb();
	return KErrNone;
	}

// the bank: AArch64 format, stage 1 with stage 2 bypassed (the hypervisor nests its own stage 2), programmed as
// Linux's working context for IPA on this phone (C5b, read live from C1): T0SZ 16, so the walk starts at level 0 with
// a table descriptor. A level-1-start table (T0SZ 32, 1 GB blocks at the top) faulted at level 0.
static void Program(TInt aCb, TPhysAddr aTtbr)
	{
	G1(ECba2r + 4 * aCb) = 1;									// VA64
	G1(ECbar + 4 * aCb) = (0xfu << 12) | (1u << 16) | (3u << 8);	// TYPE S1 + S2 bypass, BPSHCFG NSH, MEMATTR WB (weakest)
	C(aCb, ESctlr) = 0;
	C(aCb, EActlr) = 1;											// Linux's (MMU-500 next-page prefetch off)
	C(aCb, ETcr2) = 0x00038075;									// Linux's: PASize 48 bits, 16-bit ASID, SEP upstream
	*(volatile TUint64*)&C(aCb, ETtbr0) = aTtbr;				// ASID 0
	C(aCb, ETcr) = 16 | (1u << 23);								// T0SZ 16, 4 KB granule, walks NC, EPD1 (no TTBR1)
	C(aCb, EMair0) = 0xf404ff44;								// Linux's: attr0 normal non-cacheable (ours), WB, device
	C(aCb, EMair1) = 0;
	C(aCb, EFsr) = 0xffffffff;									// clear stale faults
	C(aCb, ETlbiAll) = 0;
	C(aCb, ETlbSync) = 0;
	Wait(C(aCb, ETlbStatus));
	C(aCb, ESctlr) = 1 | (1u << 1) | (1u << 2) | (1u << 5);		// M, TRE, AFE, CFRE (status, no IRQ)
	__e32_memory_barrier();
	}

// the highest bank nobody routes to, not enabled and not one of ours; -1 if none
static TInt FreeBank()
	{
	TUint64 used = 0;
	for (TInt n = 0; n < Smrs; ++n)
		{
		TUint32 s2cr = G0(ES2cr + 4 * n);
		if ((G0(ESmr + 4 * n) >> 31) && ((s2cr >> 16) & 3) == 0)
			used |= 1ull << (s2cr & 0x3f);
		}
	for (TInt i = 0; i < KMaxCtx; ++i)
		if (Ctx[i].iCb >= 0)
			used |= 1ull << Ctx[i].iCb;
	if (Cb >= 0)
		used |= 1ull << Cb;
	for (TInt cb = Cbs - 1; cb >= 0; --cb)
		if (!(used >> cb & 1) && !(C(cb, ESctlr) & 1))
			return cb;
	return -1;
	}

// streams aId under aMask through bank aCb: the SMR it took (or already had: a retry), KErrInUse if another match
// covers them, KErrOverflow if no SMR is free. aWrite EFalse only checks.
static TInt Route(TUint32 aId, TUint32 aMask, TInt aCb, TBool aWrite)
	{
	NKern::FMWait(&SmrLock);
	TInt freeSmr = KErrOverflow, r = KErrNone;
	for (TInt n = 0; n < Smrs && r == KErrNone; ++n)
		{
		TUint32 smr = G0(ESmr + 4 * n);
		if (!(smr >> 31))
			{
			freeSmr = n;										// the last free one
			continue;
			}
		TUint32 id = smr & 0x7fff, mask = (smr >> 16) & 0x7fff, s2cr = G0(ES2cr + 4 * n);
		if (aCb >= 0 && id == aId && mask == aMask && (s2cr & 0xff) == (TUint32)aCb)
			r = n + 1;											// ours already
		else if (!((id ^ aId) & ~(mask | aMask) & 0x7fff))
			r = KErrInUse;										// someone already routes these streams
		}
	if (r > 0)
		r -= 1;
	else if (r == KErrNone && (r = freeSmr) >= 0 && aWrite)
		{
		G0(ES2cr + 4 * freeSmr) = (TUint32)aCb;					// translate through aCb, then SMR valid last
		G0(ESmr + 4 * freeSmr) = (1u << 31) | ((aMask & 0x7fff) << 16) | (aId & 0x7fff);
		G0(ETlbiAllNsnh) = 0;
		G0(ETlbGSync) = 0;
		Wait(G0(ETlbGStatus));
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

TInt Smmu_Attach(const TUint32* aStreams, TInt aCount)
	{
	if (aCount < 1 || aCount > 4)
		return KErrArgument;
	Geometry();
	for (TInt i = 0; i < KMaxCtx; ++i)							// a retry: the same streams have a context already
		if (Ctx[i].iCb >= 0 && Ctx[i].iNum == aCount && !memcompare((const TUint8*)Ctx[i].iStreams, aCount * 4,
			(const TUint8*)aStreams, aCount * 4))
			return i;
	TInt c = 0;
	while (c < KMaxCtx && Ctx[c].iCb >= 0)
		++c;
	if (c == KMaxCtx)
		return KErrOverflow;
	for (TInt i = 0; i < aCount; ++i)
		{
		TInt r = Route(aStreams[i], 0, -1, EFalse);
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
	TInt cb = FreeBank();
	if (cb < 0)
		return KErrOverflow;									// shortcut: the tables stay allocated (boot-time only)
	Program(cb, x.iTbl);
	x.iCb = cb;
	x.iNum = aCount;
	TInt smr[4];
	for (TInt i = 0; i < aCount; ++i)
		{
		x.iStreams[i] = aStreams[i];
		if ((smr[i] = Route(aStreams[i], 0, cb, ETrue)) < 0)
			return smr[i];
		}
	Kern::Printf("[smmu] context %d (bank %d, table %08x): %d streams from %x, SMR %d..%d; smr %08x s2cr %08x sctlr %08x",
		c, cb, (TUint32)x.iTbl, aCount, aStreams[0], smr[0], smr[aCount - 1], G0(ESmr + 4 * smr[0]),
		G0(ES2cr + 4 * smr[0]), C(cb, ESctlr));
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
		C(x.iCb, ETlbiAll) = 0;
	else
		for (TUint32 o = 0; o < aSize; o += 0x1000)
			*(volatile TUint64*)&C(x.iCb, ETlbiVa) = (aIova + o) >> 12;	// ASID 0
	C(x.iCb, ETlbSync) = 0;
	Wait(C(x.iCb, ETlbStatus));
	}

void Smmu_GlobalFault(TUint32& aGfsr, TUint64& aGfar, TUint32& aGfsynr0)
	{
	aGfsr = G0(0x048);
	aGfar = *(volatile TUint64*)&G0(0x040);
	aGfsynr0 = G0(0x050);
	}

static TInt Fault(TInt aCb, TUint32& aFsr, TUint64& aFar, TUint32& aFsynr)
	{
	if (aCb < 0)
		return KErrNotReady;
	aFsr = C(aCb, EFsr);
	aFar = *(volatile TUint64*)&C(aCb, EFar);
	aFsynr = C(aCb, EFsynr0);
	return KErrNone;
	}

TInt Smmu_Fault(TUint32& aFsr, TUint64& aFar, TUint32& aFsynr) { return Fault(Cb, aFsr, aFar, aFsynr); }

TInt Smmu_CtxFault(TInt aCtx, TUint32& aFsr, TUint64& aFar, TUint32& aFsynr)
	{
	return Fault(aCtx >= 0 && aCtx < KMaxCtx ? Ctx[aCtx].iCb : -1, aFsr, aFar, aFsynr);
	}

// SPDX-License-Identifier: Apache-2.0
// qcom_smmu.h -- the apps SMMU (MMU-500 at 0x15000000, qcom_smmu.cpp): an identity-mapped context for some streams
// (telephony C5b: IPA's 0x720/0x722), and translating contexts with their own page tables (Venus VN3); the same
// translating contexts on the Adreno SMMU at 0x5040000 (GX1), and its GPU context with split tables (GX2).
#ifndef QCOM_SMMU_H
#define QCOM_SMMU_H

// streams matching aId under aMask translate through a stage-1 context mapping IOVA == PA for the low 4 GB
// (normal non-cacheable). KErrNone, or KErrInUse if a stream match already covers them, KErrOverflow if no free slot.
TInt Smmu_IdentityMap(TUint32 aId, TUint32 aMask);
// the context's fault status/address for the monitor (KErrNotReady before Smmu_IdentityMap)
TInt Smmu_Fault(TUint32& aFsr, TUint64& aFar, TUint32& aFsynr);
void Smmu_GlobalFault(TUint32& aGfsr, TUint64& aGfar, TUint32& aGfsynr0);	// unmatched/global faults (sGFSR)

// a translating context for aCount (1-4) streams, each an exact match (mask 0): its own stage-1 table over the low
// 4 GB of IOVA, nothing mapped. Returns the context (>= 0; the same one again for the same streams), KErrInUse if a
// match already covers a stream, KErrOverflow if no bank or SMR is free. Thread context.
// aUnit: 0 the apps SMMU, 1 the Adreno SMMU (GX1: the GMU's stream 5; CX must be powered).
TInt Smmu_Attach(const TUint32* aStreams, TInt aCount, TInt aUnit = 0);
// 4 KB pages, normal non-cacheable, read/write: [aIova, aIova + aSize) -> aPhys. KErrAlreadyExists if any page there
// is mapped. Map/Unmap of one context aren't locked against each other: one caller (its driver) at a time.
TInt Smmu_Map(TInt aCtx, TUint32 aIova, TPhysAddr aPhys, TUint32 aSize);
void Smmu_Unmap(TInt aCtx, TUint32 aIova, TUint32 aSize);	// then TLBIVA (or TLBIALL past 64 pages) and a sync
TInt Smmu_CtxFault(TInt aCtx, TUint32& aFsr, TUint64& aFar, TUint32& aFsynr);
void Smmu_Ids(TInt aUnit, TUint32& aCr0, TUint32& aIdr0, TUint32& aIdr1);	// sCR0, IDR0, IDR1
// a unit still in CLIENTPD (nobody set it up): every stream match invalid, S2CRs bypass, banks off, then CLIENTPD
// cleared. Leaves a set-up unit alone. Returns sCR0 as it was.
TUint32 Smmu_Enable(TInt aUnit);

// GX2, the Adreno GPU's context (thread context unless said): stream aStream exact-matched to bank aCb of unit aUnit
// with split tables, aTtbr1 the global table (upper VAs), aTtbr0 an address space's (lower VAs); context fault
// interrupt on. KErrInUse if another stream or owner holds the bank, KErrNotSupported if the unit's VAs are < 48 bits.
TInt Smmu_AttachSplit(TInt aUnit, TUint32 aStream, TInt aCb, TPhysAddr aTtbr0, TPhysAddr aTtbr1);
void Smmu_SetTtbr0(TInt aUnit, TInt aCb, TPhysAddr aTtbr0);	// from the CPU, then TLBIALL: only while the GPU is idle
TUint64 Smmu_Ttbr0(TInt aUnit, TInt aCb);					// what the bank holds (shows whether the CP switched it)
void Smmu_TlbiAll(TInt aUnit, TInt aCb);					// after unmapping
// the bank's fault: FSR (0 = none), FAR, FSYNR0, the stream (CBFRSYNRA); a fault is cleared. Any context.
TUint32 Smmu_BankFault(TInt aUnit, TInt aCb, TUint64& aFar, TUint32& aFsynr0, TUint32& aSid);

// Stage-1 page tables a driver owns (the Adreno address spaces): 4 KB pages over [aBase, aBase + 4 GB), aBase whole GBs
// below 508 GB. Map/Unmap of one table aren't locked against each other; the caller invalidates the TLB after Unmap.
struct SSmmuPt;
enum TSmmuPtFlags { ESmmuPtReadOnly = 1, ESmmuPtPrivileged = 2, ESmmuPtNotGlobal = 4 };
TInt Smmu_PtNew(SSmmuPt*& aPt, TUint64 aBase);
void Smmu_PtFree(SSmmuPt* aPt);								// nothing may walk it any more
TPhysAddr Smmu_PtRoot(const SSmmuPt* aPt);					// for TTBRn
TInt Smmu_PtMap(SSmmuPt* aPt, TUint64 aVa, TPhysAddr aPhys, TUint32 aSize, TUint32 aFlags);	// KErrAlreadyExists
void Smmu_PtUnmap(SSmmuPt* aPt, TUint64 aVa, TUint32 aSize);
#endif

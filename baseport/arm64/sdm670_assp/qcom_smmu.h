// SPDX-License-Identifier: Apache-2.0
// qcom_smmu.h -- the apps SMMU (MMU-500 at 0x15000000, qcom_smmu.cpp): an identity-mapped context for some streams
// (telephony C5b: IPA's 0x720/0x722), and translating contexts with their own page tables (Venus VN3); the same
// translating contexts on the Adreno SMMU at 0x5040000 (GX1).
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
#endif

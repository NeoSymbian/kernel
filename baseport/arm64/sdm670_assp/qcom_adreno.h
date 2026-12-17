// SPDX-License-Identifier: Apache-2.0
// qcom_adreno.h -- the Adreno 615's CP and its address spaces (qcom_adreno.cpp, docs hardware/gpu.md GX2 + GX3): the
// PDD side the NeoGpu LDD (d_gpu.cpp, GX4) wires to its hooks; GX5's hang recovery and idle collapse. Thread context
// unless said.
#ifndef QCOM_ADRENO_H
#define QCOM_ADRENO_H
#include "neo_gpu_hw.h"

// A process's GPU addresses (TTBR0), as Linux msm's per-process VM on A615 (ADRENO_VM_START, the 4 GB quirk)
const TUint64 KAdrenoVaStart = 0x100000000ull, KAdrenoVaSize = 0x100000000ull;

// After GX1's boot (GX on, qcom_gmu.cpp step 4): the GPU's SMMU context (TTBR1 global, TTBR0 per address space), the
// SQE, the ring, the a6xx init, CP_ME_INIT, the zap shader (PAS 13) and CP_SET_SECURE_MODE 0, the RBBM interrupt.
// KErrNone once the CP runs non-secure. aSecvid: if TZ refuses the zap, leave secure mode by writing
// RBBM_SECVID_TRUST_CNTL instead (Linux's no-zap path: on a secure device that write faults); again after a refusal
// it continues from there.
TInt Adreno_Init(const TNeoGpuFw& aFw, TBool aSecvid);
TBool Adreno_Running();										// running, recovering or in slumber: submits will run
TInt Adreno_Wake();											// GX on again after an idle collapse; KErrNone: running
// GX6: aFn(aPtr) under the power lock (no recovery, slumber or wake beside it) while the CP runs with GX on; else
// KErrNotReady. For the GMU's DCVS (qcom_gmu.cpp).
TInt Adreno_GxOnDo(TInt (*aFn)(TAny*), TAny* aPtr);

struct SAdrenoAs;
TInt Adreno_AddrSpaceCreate(SAdrenoAs*& aAs);				// an empty TTBR0 table over KAdrenoVaStart + 4 GB
TInt Adreno_AddrSpaceDestroy(SAdrenoAs* aAs);				// KErrInUse while its last submit hasn't retired
// [aIova, aIova + aSize) -> aPhys, 4 KB pages, write-combined (normal non-cacheable) on the GPU's side
TInt Adreno_Map(SAdrenoAs* aAs, TUint64 aIova, TPhysAddr aPhys, TUint32 aSize, TBool aReadOnly);
void Adreno_Unmap(SAdrenoAs* aAs, TUint64 aIova, TUint32 aSize);	// then the TLB is invalidated
// one IB (aIbDwords at GPU address aIb) under aAs's table; aFence: its sequence number, retired in order.
// KErrNotReady before Adreno_Init, while recovering or in slumber (Adreno_Wake); KErrOverflow if the ring is full;
// KErrInUse in CPU-switch mode while another address space's work is still running (retry after a retire).
TInt Adreno_Submit(SAdrenoAs* aAs, TUint64 aIb, TUint32 aIbDwords, TUint32& aFence);
TBool Adreno_Retired(TUint32 aFence);						// any context
// called on NeoGpu_DfcQ() after the retired fence moved, a GPU error came or a hang was recovered
void Adreno_SetRetireHook(void (*aFn)(TAny*), TAny* aPtr);
// GX5: hangs recovered so far and the first fence of the last one (it and every later fence then count as retired,
// though none of them ran); SMMU faults so far and the fence of the IB that ran at the last one (CP scratch 2 + 1)
void Adreno_Faults(TUint32& aHangs, TUint32& aHungFence, TUint32& aSmmuFaults, TUint32& aFaultFence);

// the monitor's "gpu cp|selftest|hang|stress|idle" (from qcom_gmu.cpp's Gpu_Monitor), and its status lines
void Adreno_Monitor(TInt aArgc, const TPtrC8* aArg, const TUint64* aNum, const TNeoGpuFw* aFw, TBool aGxOn);
void Adreno_Status();

// qcom_gmu.cpp's side (GX5): GX off and on again through the GMU's OOBs while it runs; SPTPRAC on again
TInt Gmu_GxOff();
TInt Gmu_GxOn();
void Gmu_SptpracOn();
#endif

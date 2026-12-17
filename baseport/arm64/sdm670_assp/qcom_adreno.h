// SPDX-License-Identifier: Apache-2.0
// qcom_adreno.h -- the Adreno 615's CP and its address spaces (qcom_adreno.cpp, docs hardware/gpu.md GX2 + GX3): the
// PDD side the NeoGpu LDD (d_gpu.cpp, GX4) wires to its hooks. Thread context unless said.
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
TBool Adreno_Running();

struct SAdrenoAs;
TInt Adreno_AddrSpaceCreate(SAdrenoAs*& aAs);				// an empty TTBR0 table over KAdrenoVaStart + 4 GB
TInt Adreno_AddrSpaceDestroy(SAdrenoAs* aAs);				// KErrInUse while its last submit hasn't retired
// [aIova, aIova + aSize) -> aPhys, 4 KB pages, write-combined (normal non-cacheable) on the GPU's side
TInt Adreno_Map(SAdrenoAs* aAs, TUint64 aIova, TPhysAddr aPhys, TUint32 aSize, TBool aReadOnly);
void Adreno_Unmap(SAdrenoAs* aAs, TUint64 aIova, TUint32 aSize);	// then the TLB is invalidated
// one IB (aIbDwords at GPU address aIb) under aAs's table; aFence: its sequence number, retired in order.
// KErrNotReady before Adreno_Init; KErrOverflow if the ring is full; KErrInUse in CPU-switch mode while another
// address space's work is still running (retry after a retire).
TInt Adreno_Submit(SAdrenoAs* aAs, TUint64 aIb, TUint32 aIbDwords, TUint32& aFence);
TBool Adreno_Retired(TUint32 aFence);						// any context
// called from the retire DFC (thread context, DFC queue 0) after the retired fence moved or a GPU error came
void Adreno_SetRetireHook(void (*aFn)(TAny*), TAny* aPtr);

// the monitor's "gpu cp [secvid]", "gpu selftest [cpu]" (from qcom_gmu.cpp's Gpu_Monitor), and its status line
void Adreno_Monitor(TInt aArgc, const TPtrC8* aArg, const TNeoGpuFw* aFw, TBool aGxOn);
void Adreno_Status();
#endif

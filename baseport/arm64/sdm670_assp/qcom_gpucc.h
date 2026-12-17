// SPDX-License-Identifier: Apache-2.0
// qcom_gpucc.h -- the GPU's clocks and CX power (qcom_gpucc.cpp, docs hardware/gpu.md GX1). Thread context.
#ifndef QCOM_GPUCC_H
#define QCOM_GPUCC_H
// GPLL0 GPU taps voted, GCC GPU branches, the CX GDSC voted on, the GMU clock at 200 MHz, the GMU and CXO branches
TInt GpuCc_PowerOn();
TBool GpuCc_CxOn();											// CX's hardware status: GMU/SMMU registers are reachable
void GpuCc_Report(TDes8& aOut);								// GDSC and GMU clock registers (always readable)
#endif

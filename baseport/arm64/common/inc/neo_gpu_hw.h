// SPDX-License-Identifier: Apache-2.0
// neo_gpu_hw.h -- what the generic NeoGpu LDD (d_gpu.cpp) asks of a board's GPU: the PDD-like hook. A board with a
// GPU defines these (bonito: qcom_gmu.cpp, GX1); d_gpu.cpp's weak defaults say "no GPU", so the channel won't open.
// Thread context, called with the LDD's mutex held.
#ifndef NEO_GPU_HW_H
#define NEO_GPU_HW_H

const TInt KNeoGpuZapSegs = 8;								// zap program headers kept (by index)

struct TNeoGpuBlob { TUint8* iData; TUint32 iLen; };			// a whole firmware file, in kernel memory
struct TNeoGpuFw { TNeoGpuBlob iSqe, iGmu, iZapMdt, iZapSeg[KNeoGpuZapSegs]; };

TInt NeoGpuHw_Probe();										// KErrNone: this board has a GPU
TInt NeoGpuHw_Start(const TNeoGpuFw& aFw);					// power, GMU boot, GX on; KErrNone once the GPU answers
TInt NeoGpuHw_Param(TUint32 aParam, TUint64& aValue);		// TNeoGpuParamId; KErrNotSupported for the rest
#endif

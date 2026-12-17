// SPDX-License-Identifier: Apache-2.0
// neo_gpu_hw.h -- what the generic NeoGpu LDD (d_gpu.cpp) asks of a board's GPU: the PDD-like hook. A board with a
// GPU defines these (bonito: qcom_gmu.cpp, GX1); d_gpu.cpp's weak defaults say "no GPU", so the channel won't open.
// Thread context, called with the LDD's mutex held (Probe excepted).
#ifndef NEO_GPU_HW_H
#define NEO_GPU_HW_H

const TInt KNeoGpuZapSegs = 8;								// zap program headers kept (by index)

struct TNeoGpuBlob { TUint8* iData; TUint32 iLen; };			// a whole firmware file, in kernel memory
struct TNeoGpuFw { TNeoGpuBlob iSqe, iGmu, iZapMdt, iZapSeg[KNeoGpuZapSegs]; };

TInt NeoGpuHw_Probe();										// KErrNone: this board has a GPU
TInt NeoGpuHw_Start(const TNeoGpuFw& aFw);					// power, GMU boot, GX on; KErrNone once the GPU answers
TInt NeoGpuHw_Param(TUint32 aParam, TUint64& aValue);		// TNeoGpuParamId; KErrNotSupported for the rest

// GX4: address spaces, buffers and submits (the PDD part of the uAPI). The weak defaults give buffers without a GPU
// (one null address space, maps that succeed) and refuse SUBMIT with KErrNotSupported (bonito until GX3).
struct TNeoGpuHwCmd { TUint64 iIova; TUint32 iSize; TUint32 iType; };	// bytes; KNeoGpuCmdBuf / IbTarget / CtxRestore
struct TNeoGpuHwJob { TAny* iAs; TUint32 iQueue, iPrio, iSeqno; const TNeoGpuHwCmd* iCmds; TInt iNrCmds; TAny* iCookie; };
TInt NeoGpuHw_AsCreate(TAny*& aAs);							// a channel's GPU address space (its TTBR0)
void NeoGpuHw_AsDestroy(TAny* aAs);							// once nothing in it is mapped or running
TInt NeoGpuHw_Map(TAny* aAs, TUint64 aIova, TUint32 aPhys, TUint32 aSize, TUint32 aFlags);	// contiguous; KNeoGpuBo*
void NeoGpuHw_Unmap(TAny* aAs, TUint64 aIova, TUint32 aSize);
// KErrNone: the job runs and NeoGpu_Retire(aJob.iCookie, ...) follows. Jobs come in seqno order per queue; iCmds stays
// valid until the retire. An error fails the job (its fence signals with that error).
TInt NeoGpuHw_Submit(const TNeoGpuHwJob& aJob);

// The LDD's side, for the board: a job is done (KErrNone) or faulted (KErrAbort). Call it from a DFC on NeoGpu_DfcQ()
// (thread context, the LDD's lock not held).
void NeoGpu_Retire(TAny* aCookie, TInt aResult);
TDfcQue* NeoGpu_DfcQ();
#endif

// SPDX-License-Identifier: Apache-2.0
// neo_gpu.h -- the NeoGpu LDD's user interface, v1 (docs hardware/gpu.md "The uAPI, v1").
//
// One RBusLogicalChannel per process ("NeoGpu"). The ops mirror the subset of Linux msm's uAPI that Mesa's freedreno
// msm backend uses (drm/msm_drm.h names in the comments), so neodrm maps ioctls 1:1. Kernel (ILP32 AArch64) and user
// (AArch32) both have 32-bit pointers; every struct has fixed-width fields and 8-byte alignment, so one layout serves
// both. Mirrored in e32-rs crates/e32-sys/src/gpu.rs: change both together and bump KNeoGpuVersion.
#ifndef NEO_GPU_H
#define NEO_GPU_H

#include <e32def.h>

const TInt KNeoGpuVersion = 1;								// TVersion(1, 0, 0) at DoCreate
_LIT(KNeoGpuName, "NeoGpu");

// DoControl(function, a1, a2): a1 points at the op's struct (in/out), a2 unused unless noted.
enum TNeoGpuControl
	{
	ENeoGpuGetParam = 1,									// DRM_MSM_GET_PARAM: TNeoGpuParam
	ENeoGpuSetParam,										// DRM_MSM_SET_PARAM: TNeoGpuParam (COMM, CMDLINE, SYSPROF: accepted, ignored)
	ENeoGpuGemNew,											// DRM_MSM_GEM_NEW: TNeoGpuGemNew
	ENeoGpuGemInfo,											// DRM_MSM_GEM_INFO: TNeoGpuGemInfo
	ENeoGpuGemClose,										// DRM_IOCTL_GEM_CLOSE: a1 = handle (by value)
	ENeoGpuGemCpuPrep,										// DRM_MSM_GEM_CPU_PREP: TNeoGpuCpuPrep (waits, then cache maintenance)
	ENeoGpuGemCpuFini,										// DRM_MSM_GEM_CPU_FINI: a1 = handle (cleans the CPU's writes)
	ENeoGpuGemMadvise,										// DRM_MSM_GEM_MADVISE: TNeoGpuMadvise (no purging in v1: retained = 1)
	ENeoGpuGemExport,										// prime export: TNeoGpuShare (handle -> chunk handle in this process)
	ENeoGpuGemImport,										// prime import: TNeoGpuShare (chunk handle -> handle); also any
															// physically contiguous shared chunk, e.g. a NeoDisplay buffer (GX8:
															// cached, so its user keeps it coherent with ENeoGpuGemSync)
	ENeoGpuQueueNew,										// DRM_MSM_SUBMITQUEUE_NEW: TNeoGpuQueue
	ENeoGpuQueueClose,										// DRM_MSM_SUBMITQUEUE_CLOSE: a1 = queue id (by value)
	ENeoGpuQueueQuery,										// DRM_MSM_SUBMITQUEUE_QUERY: TNeoGpuQueueQuery (faults)
	ENeoGpuSubmit,											// DRM_MSM_GEM_SUBMIT: TNeoGpuSubmit
	ENeoGpuWaitFence,										// DRM_MSM_WAIT_FENCE: TNeoGpuWait (blocking, with timeout)
	ENeoGpuLoadFirmware,									// GPUINIT.EXE only (ECapabilityCommDD): TNeoGpuFirmware
	ENeoGpuSyncobjCreate,									// DRM_IOCTL_SYNCOBJ_CREATE: TNeoGpuSyncobj (iFlags bit 0 = signaled)
	ENeoGpuSyncobjDestroy,									// DRM_IOCTL_SYNCOBJ_DESTROY: a1 = handle (by value)
	ENeoGpuSyncobjReset,									// DRM_IOCTL_SYNCOBJ_RESET: TNeoGpuSyncobjArray
	ENeoGpuSyncobjSignal,									// DRM_IOCTL_SYNCOBJ_SIGNAL (and TIMELINE_SIGNAL): TNeoGpuSyncobjArray
	ENeoGpuSyncobjWait,										// DRM_IOCTL_SYNCOBJ_WAIT (and TIMELINE_WAIT): TNeoGpuSyncobjWait, blocking
	ENeoGpuSyncobjQuery,									// DRM_IOCTL_SYNCOBJ_QUERY: TNeoGpuSyncobjArray (points out)
	ENeoGpuSyncobjExport,									// a sync object's current fence -> a handle another process can import: TNeoGpuShare
	ENeoGpuSyncobjImport,									// the reverse: TNeoGpuShare (iHandle = the new sync object)
	ENeoGpuGemSync,											// NeoSymbian (GX8), not in msm_drm.h: TNeoGpuGemSync (cache maintenance of rows)
	};

// DoRequest(function, status, a1): asynchronous ops.
enum TNeoGpuRequest
	{
	ENeoGpuNotifyFence = 1,									// a1 = TNeoGpuWait*: completes KErrNone when retired, KErrAbort if the submit faulted
	ENeoGpuNotifySyncobj = 2,								// a1 = TNeoGpuSyncobjWait*: as SyncobjWait, asynchronous
	};
const TUint KNeoGpuCancelFence = 1, KNeoGpuCancelSyncobj = 2;	// DoCancel mask bits

// MSM_PARAM_*: same numbers as msm_drm.h, so neodrm passes them through.
enum TNeoGpuParamId
	{
	ENeoGpuParamGpuId = 1,									// 615
	ENeoGpuParamGmemSize = 2,
	ENeoGpuParamChipId = 3,									// 0x06010500
	ENeoGpuParamMaxFreq = 4,								// Hz, from the speed bin
	ENeoGpuParamTimestamp = 5,								// the GPU's always-on counter
	ENeoGpuParamGmemBase = 6,
	ENeoGpuParamPriorities = 7,								// 1 in v1 (one ring)
	ENeoGpuParamPpPgtable = 8,								// 1: per-process page tables
	ENeoGpuParamFaults = 9,
	ENeoGpuParamSuspends = 0xa,
	ENeoGpuParamSysprof = 0xb,
	ENeoGpuParamComm = 0xc,
	ENeoGpuParamCmdline = 0xd,
	ENeoGpuParamVaStart = 0xe,
	ENeoGpuParamVaSize = 0xf,
	ENeoGpuParamUcheTrapBase = 0x14,
	ENeoGpuParamCurFreq = 0x100,							// NeoSymbian (GX6), not in msm_drm.h: Hz now (the DCVS level)
	};

struct TNeoGpuParam { TUint32 iPipe; TUint32 iParam; TUint64 iValue; TUint32 iLen; TUint32 iPad; };
const TUint32 KNeoGpuPipe3d0 = 0x10;						// MSM_PIPE_3D0, what Mesa sends (0 is taken too)

// MSM_BO_*: same values. WC (and UNCACHED, taken as WC) buffers need no cache maintenance. CACHED (GL5) buffers are
// mapped cacheable for the CPU, but the Adreno doesn't snoop (no dma-coherent on its SMMU in the DTB), so the driver
// keeps them coherent: every SUBMIT that lists one cleans it (the CPU's writes reach memory before the GPU reads),
// and GEM_CPU_PREP invalidates it once the GPU is done (the CPU then reads the GPU's writes, not stale lines). So the
// CPU must call GEM_CPU_PREP before it reads what the GPU wrote, and must not touch the buffer while a submit runs.
// CACHED_COHERENT (hardware coherence) is refused (KErrNotSupported): freedreno's probe then keeps its command
// buffers and fence page WC.
const TUint32 KNeoGpuBoScanout = 0x00000001;				// also importable by the display (d_display)
const TUint32 KNeoGpuBoGpuReadOnly = 0x00000002;
const TUint32 KNeoGpuBoCached = 0x00010000;
const TUint32 KNeoGpuBoWc = 0x00020000;
const TUint32 KNeoGpuBoUncached = 0x00040000;
const TUint32 KNeoGpuBoCachedCoherent = 0x00080000;

struct TNeoGpuGemNew { TUint64 iSize; TUint32 iFlags; TUint32 iHandle; };	// out: iHandle

// MSM_INFO_*: GET_OFFSET answers with a chunk handle opened in the caller's process (iValue), which the user side
// maps with RChunk; GET_IOVA with the buffer's GPU address in this channel's page table.
enum TNeoGpuInfoId { ENeoGpuInfoGetOffset = 0, ENeoGpuInfoGetIova = 1, ENeoGpuInfoSetName = 2, ENeoGpuInfoGetName = 3,
	ENeoGpuInfoSetIova = 4, ENeoGpuInfoGetFlags = 5, ENeoGpuInfoSetMetadata = 6, ENeoGpuInfoGetMetadata = 7 };
struct TNeoGpuGemInfo { TUint32 iHandle; TUint32 iInfo; TUint64 iValue; TUint32 iLen; TUint32 iPad; };

const TUint32 KNeoGpuPrepRead = 0x01, KNeoGpuPrepWrite = 0x02, KNeoGpuPrepNoSync = 0x04;
// Timeouts (here, TNeoGpuWait, TNeoGpuSyncobjWait) are relative, in ns: neodrm turns Mesa's absolute CLOCK_MONOTONIC
// times into the time left. 0 = poll. Expiry is KErrTimedOut (-ETIMEDOUT), a faulted submit KErrAbort (-EIO).
struct TNeoGpuCpuPrep { TUint32 iHandle; TUint32 iOp; TInt64 iTimeoutNs; };

struct TNeoGpuMadvise { TUint32 iHandle; TUint32 iMadv; TUint32 iRetained; TUint32 iPad; };
// Export: in iHandle, out iChunk (a new chunk handle owned by the caller). Import: the reverse; importing a buffer this
// channel already holds returns its existing handle (drm prime semantics).
struct TNeoGpuShare { TUint32 iHandle; TInt32 iChunk; };

// GX8: the Adreno doesn't snoop the CPU's caches (its SMMU maps everything normal non-cacheable, qcom_smmu.cpp), so a
// cached buffer (an imported display buffer) needs maintenance around the GPU's use: CLEAN what the CPU wrote before
// the GPU reads it; FLUSH (clean + invalidate) what the GPU will write, before the submit (no dirty line may land on
// it later) and after its fence (no stale line may be read). iRows rows of iBytes from iOffset, iStride apart. WC
// buffers: nothing to do. GEM_CPU_PREP (flush) / GEM_CPU_FINI (clean) do the same for the whole buffer. A CACHED
// buffer made by GEM_NEW is also cleaned whole at every SUBMIT that lists it; an imported one is not (its rows are).
const TUint32 KNeoGpuSyncClean = 1, KNeoGpuSyncFlush = 2;
struct TNeoGpuGemSync { TUint32 iHandle; TUint32 iOp; TUint32 iOffset; TUint32 iStride; TUint32 iBytes; TUint32 iRows; };

struct TNeoGpuQueue { TUint32 iFlags; TUint32 iPrio; TUint32 iId; TUint32 iPad; };
struct TNeoGpuQueueQuery { TUint64 iData; TUint32 iId; TUint32 iParam; TUint32 iLen; TUint32 iPad; };

// DRM_MSM_GEM_SUBMIT. Every pointer is a user address in the caller's process (32 bits, widened to 64). iFlags: the
// pipe (KNeoGpuPipe3d0) and msm's MSM_SUBMIT_* bits are accepted and ignored except SYNCOBJ_IN/OUT (fence fds: none).
const TUint32 KNeoGpuSubmitSyncobjIn = 0x08000000, KNeoGpuSubmitSyncobjOut = 0x04000000;	// MSM_SUBMIT_SYNCOBJ_IN/OUT
const TUint32 KNeoGpuSubmitBoRead = 0x0001, KNeoGpuSubmitBoWrite = 0x0002, KNeoGpuSubmitBoDump = 0x0004;
struct TNeoGpuSubmitBo { TUint32 iFlags; TUint32 iHandle; TUint64 iPresumed; };
const TUint32 KNeoGpuCmdBuf = 0x0001, KNeoGpuCmdIbTarget = 0x0002, KNeoGpuCmdCtxRestore = 0x0003;
struct TNeoGpuSubmitCmd { TUint32 iType; TUint32 iSubmitIdx; TUint32 iSubmitOffset; TUint32 iSize; TUint32 iPad;
	TUint32 iNrRelocs; TUint64 iRelocs; TUint64 iIova; };		// relocs: must be 0 in v1 (softpin only)
struct TNeoGpuSubmit { TUint32 iFlags; TUint32 iFence; TUint32 iNrBos; TUint32 iNrCmds; TUint64 iBos; TUint64 iCmds;
	TInt32 iFenceFd; TUint32 iQueueId; TUint64 iInSyncobjs; TUint64 iOutSyncobjs; TUint32 iNrInSyncobjs;
	TUint32 iNrOutSyncobjs; TUint32 iSyncobjStride; TUint32 iPad; };	// iFenceFd unused (-1); out: iFence

struct TNeoGpuWait { TUint32 iFence; TUint32 iPad; TInt64 iTimeoutNs; TUint32 iQueueId; TUint32 iPad2; };

// Sync objects (DRM_IOCTL_SYNCOBJ_*): binary or timeline (iPoints != 0). A submit signals its out sync objects when it
// retires and waits for its in sync objects before it runs (TNeoGpuSubmit iInSyncobjs/iOutSyncobjs point at arrays
// of TNeoGpuSyncobjRef, iSyncobjStride = sizeof(TNeoGpuSyncobjRef)).
struct TNeoGpuSyncobj { TUint32 iHandle; TUint32 iFlags; };
struct TNeoGpuSyncobjRef { TUint32 iHandle; TUint32 iFlags; TUint64 iPoint; };
const TUint32 KNeoGpuSyncobjRefReset = 0x1;					// MSM_SUBMIT_SYNCOBJ_RESET: an in sync object, reset once taken
const TUint32 KNeoGpuSyncobjQueryLastSubmitted = 0x1;		// DRM_SYNCOBJ_QUERY_FLAGS_LAST_SUBMITTED (SyncobjArray iFlags)
struct TNeoGpuSyncobjArray { TUint64 iHandles; TUint64 iPoints; TUint32 iCount; TUint32 iFlags; };
const TUint32 KNeoGpuWaitAll = 0x1, KNeoGpuWaitForSubmit = 0x2, KNeoGpuWaitAvailable = 0x4;
struct TNeoGpuSyncobjWait { TUint64 iHandles; TUint64 iPoints; TInt64 iTimeoutNs; TUint32 iCount; TUint32 iFlags;
	TUint32 iFirstSignaled; TUint32 iPad; };				// out: iFirstSignaled (wait-any)

// GPUINIT.EXE streams each image in pieces (<= 64 KB, in order, iOffset rising; iTotal = that file's size, for a zap
// segment its .bNN file's), then ENeoGpuFwStart (no data) boots the GPU. Zap: the .mdt, then only the loadable
// segments (iSegment = the program header's index). 32 bytes, iTotal at offset 24.
enum TNeoGpuFwKind { ENeoGpuFwSqe = 1, ENeoGpuFwGmu = 2, ENeoGpuFwZapMdt = 3, ENeoGpuFwZapSegment = 4, ENeoGpuFwStart = 5 };
struct TNeoGpuFirmware { TUint32 iKind; TUint32 iSegment; TUint32 iOffset; TUint32 iLen; TUint64 iData; TUint32 iTotal; TUint32 iPad; };

#endif

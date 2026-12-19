// SPDX-License-Identifier: Apache-2.0
//
// d_gpu.cpp -- the NeoGpu LDD (docs hardware/gpu.md, uAPI neo_gpu.h), generic: one channel per process, installed at
// boot like the pipe LDD (a64_pipe.cpp). The board's GPU sits behind neo_gpu_hw.h (bonito: qcom_gmu.cpp; QEMU virt:
// the stub virt_gpu.cpp, whose fences signal at once); the weak defaults here say there is none.
// GX1: ENeoGpuLoadFirmware (the images kept in kernel memory; Start boots the GPU) and ENeoGpuGetParam.
// GX4: the rest of uAPI v1, hardware-independent: buffers (shared kernel chunks, mapped into the channel's GPU address
// space by a first-fit VA allocator), submit queues and fences, sync objects (binary and timeline), blocking and
// asynchronous waits with relative timeouts, and cleanup of everything when the channel closes (process death too).
//
// Objects (every one under GpuLock, one DMutex for the whole driver):
//  SCtx    a channel's state; it outlives the channel while jobs run (refs: the channel + each job)
//  SBo     a buffer: its chunk, global (import finds it by chunk); refs: each SMap
//  SMap    a buffer in one context: its GPU address; refs: the handle + each job that uses it
//  SQueue  a submit queue: seqnos, the jobs not retired (FIFO, in seqno order); refs: the context's list + each job
//  SJob    a submit: waits for its in fences, then goes to the hardware in queue order, then retires
//  SFence  a job's (or a signal's) completion; atomic refs, since a sync file's handle can drop one without GpuLock
//  SSyncobj  a list of (point, fence), ascending; binary = point 0
//  SWaiter   a blocking or asynchronous wait (fence, sync objects, or a buffer for CPU_PREP), checked on every change
#include <kernel/kern_priv.h>
#include "neo_gpu.h"
#include "neo_gpu_hw.h"
#include "a64_mutex.h"

__attribute__((weak)) TInt NeoGpuHw_Probe() { return KErrNotSupported; }
__attribute__((weak)) TInt NeoGpuHw_Start(const TNeoGpuFw&) { return KErrNotSupported; }
__attribute__((weak)) TInt NeoGpuHw_Param(TUint32, TUint64&) { return KErrNotSupported; }
__attribute__((weak)) TInt NeoGpuHw_AsCreate(TAny*& aAs) { aAs = NULL; return KErrNone; }
__attribute__((weak)) void NeoGpuHw_AsDestroy(TAny*) {}
__attribute__((weak)) TInt NeoGpuHw_Map(TAny*, TUint64, TUint32, TUint32, TUint32) { return KErrNone; }
__attribute__((weak)) void NeoGpuHw_Unmap(TAny*, TUint64, TUint32) {}
__attribute__((weak)) TInt NeoGpuHw_Submit(const TNeoGpuHwJob&) { return KErrNotSupported; }

const TUint32 KMaxImage = 0x100000;							// a firmware file (the SQE is 32 KB, the zap 14 KB)
const TUint32 KMaxPiece = 0x10000;

// the images, kept for the life of the boot (GX5's recovery reloads from them); iFill: bytes received in order
static TNeoGpuFw Fw;
static TUint32 Fill[3 + KNeoGpuZapSegs];
static TBool Started;
static DMutex* FwLock;
static NFastMutex FwLockInit;

static TNeoGpuBlob* Blob(const TNeoGpuFirmware& aF, TUint32*& aFill)
	{
	TInt i = aF.iKind == ENeoGpuFwSqe ? 0 : aF.iKind == ENeoGpuFwGmu ? 1 : aF.iKind == ENeoGpuFwZapMdt ? 2 :
		aF.iKind == ENeoGpuFwZapSegment && aF.iSegment < (TUint32)KNeoGpuZapSegs ? 3 + (TInt)aF.iSegment : -1;
	if (i < 0)
		return NULL;
	aFill = &Fill[i];
	return i == 0 ? &Fw.iSqe : i == 1 ? &Fw.iGmu : i == 2 ? &Fw.iZapMdt : &Fw.iZapSeg[i - 3];
	}

// one piece of a file (in order, from offset 0), or ENeoGpuFwStart. Lock held, in a critical section.
static TInt LoadLocked(const TNeoGpuFirmware& aF)
	{
	if (aF.iKind == ENeoGpuFwStart)
		{
		if (!Started && (Fill[0] != Fw.iSqe.iLen || !Fw.iSqe.iLen || Fill[1] != Fw.iGmu.iLen || !Fw.iGmu.iLen))
			return KErrNotReady;								// the SQE and the GMU image first, whole
		TInt r = NeoGpuHw_Start(Fw);
		Started = Started || r == KErrNone;
		Kern::Printf("[gpu] start: sqe %d gmu %d zap mdt %d bytes -> %d", Fw.iSqe.iLen, Fw.iGmu.iLen, Fw.iZapMdt.iLen, r);
		return r;
		}
	if (Started)
		return KErrInUse;										// the GPU runs on the images it has
	TUint32* fill = NULL;
	TNeoGpuBlob* b = Blob(aF, fill);
	if (!b)
		return KErrArgument;
	if (!aF.iLen || aF.iLen > KMaxPiece || !aF.iTotal || aF.iTotal > KMaxImage || aF.iOffset > aF.iTotal
		|| aF.iLen > aF.iTotal - aF.iOffset)
		return KErrArgument;
	if (aF.iOffset == 0)										// a file (again) from its start
		{
		Kern::Free(b->iData);
		b->iData = (TUint8*)Kern::Alloc(aF.iTotal);
		b->iLen = b->iData ? aF.iTotal : 0;
		*fill = 0;
		if (!b->iData)
			return KErrNoMemory;
		}
	else if (aF.iTotal != b->iLen || aF.iOffset != *fill)
		return KErrArgument;									// out of order, or another file's size
	TInt r = Kern::ThreadRawRead(&Kern::CurrentThread(), (const TAny*)(TLinAddr)aF.iData, b->iData + aF.iOffset, aF.iLen);
	if (r == KErrNone)
		*fill = aF.iOffset + aF.iLen;
	return r;
	}

// ---- GX4: buffers, queues, fences, sync objects
// shortcut: physically contiguous buffers up to 128 MB; page lists for NeoGpuHw_Map when big ones fail to commit
const TUint32 KMaxBoSize = 0x8000000;
const TUint32 KMaxBos = 4096, KMaxCmds = 64, KMaxSyncobjs = 256, KMaxStride = 64;	// per SUBMIT / sync object op
const TUint64 KVaStart = 0x1000000, KVaSize = 0xff000000;	// when the board doesn't say: msm's per-process start, to 4 GB
const TUint32 KCacheMask = 0x000f0000;
const TUint32 KBoFlags = KNeoGpuBoScanout | KNeoGpuBoGpuReadOnly | KCacheMask;
const TUint32 KSubmitBoFlags = KNeoGpuSubmitBoRead | KNeoGpuSubmitBoWrite | KNeoGpuSubmitBoDump;
const TUint32 KBoForeign = 0x80000000;						// GX8: an imported chunk the driver didn't make (cached)
const TUint32 KWaitFlags = KNeoGpuWaitAll | KNeoGpuWaitForSubmit | KNeoGpuWaitAvailable;

struct SFence { TUint32 iRefs; TBool iDone; TInt iResult; };
struct SBo { SBo* iNext; DChunk* iChunk; TLinAddr iKern; TUint32 iPhys, iSize, iFlags; TInt iRefs, iReaders, iWriters; };
static inline TBool BoCached(const SBo* aB) { return (aB->iFlags & KCacheMask) == KNeoGpuBoCached; }	// GEM_NEW'd or foreign
struct SMap { SMap* iNext; SBo* iBo; TUint64 iIova; TInt iRefs; TUint32 iHandle, iMark; };
struct SJob;
struct SQueue { SQueue* iNext; TUint32 iId, iPrio, iFlags, iSeqno, iRetired, iFaults, iFaultSeq; TInt iRefs; SJob* iJobs; };
struct SPoint { SPoint* iNext; TUint64 iPoint; SFence* iFence; };
struct SSyncobj { TInt iRefs; SPoint* iPoints; TUint64 iDone; };	// iDone: every point up to it signaled (pruned)
struct STable { TAny** iSlot; TInt iMax; };					// handle h = slot h - 1
struct SCtx { SCtx* iNext; TInt iRefs; TAny* iAs; TUint64 iVaStart, iVaEnd; SMap* iMaps; STable iBos, iSyncobjs;
	SQueue* iQueues; TUint32 iNextQueue, iMark; };				// iMaps: ascending iova
struct SJob { SJob* iNext; SCtx* iCtx; SQueue* iQueue; TUint32 iSeqno; SFence* iFence; TBool iRunning;
	TInt iNrMaps; SMap** iMaps; TUint8* iWrites; TInt iNrCmds; TNeoGpuHwCmd* iCmds; TInt iNrDeps; SFence** iDeps; };
enum TWaitKind { EWaitFence, EWaitSyncobj, EWaitBo };
struct SWaiter { SWaiter* iNext; SCtx* iCtx; TWaitKind iKind;
	SQueue* iQueue; TUint32 iSeqno;							// EWaitFence
	SBo* iBo; TUint32 iOp;									// EWaitBo
	TInt iCount; SSyncobj** iObjs; TUint64* iPoints; TUint32 iFlags, iFirst;	// EWaitSyncobj
	TBool iTimed; TUint32 iDeadline;						// nanokernel ticks
	NFastSemaphore* iSem; TInt iResult;						// blocking: on the waiting thread's stack
	DThread* iThread; TRequestStatus* iStatus; TInt iReq; TLinAddr iUser; };	// asynchronous

static DMutex* GpuLock;
static TDynamicDfcQue* DfcQ;
static SCtx* Ctxs;											// the open channels
static SBo* Bos;
static SWaiter* Waiters;
static TUint32 Faults;
static void TimerDfcFn(TAny*);
static TDfc TimerDfc(TimerDfcFn, NULL, 1);					// the earliest wait's timeout
static NTimer Timer;

TDfcQue* NeoGpu_DfcQ() { return DfcQ; }

static TInt Get(const TAny* aSrc, TAny* aDst, TInt aLen) { return Kern::ThreadRawRead(&Kern::CurrentThread(), aSrc, aDst, aLen); }
static TInt Put(TAny* aDst, const TAny* aSrc, TInt aLen) { return Kern::ThreadRawWrite(&Kern::CurrentThread(), aDst, aSrc, aLen); }

// a kernel copy of a user array (NULL when empty); in a critical section
static TInt GetArray(TUint64 aUser, TUint32 aCount, TUint32 aSize, TAny*& aOut)
	{
	aOut = NULL;
	if (!aCount)
		return KErrNone;
	if (!aUser || aUser >> 32)
		return KErrArgument;
	aOut = Kern::Alloc(aCount * aSize);
	if (!aOut)
		return KErrNoMemory;
	TInt r = Get((const TAny*)(TLinAddr)aUser, aOut, aCount * aSize);
	if (r != KErrNone)
		{
		Kern::Free(aOut);
		aOut = NULL;
		}
	return r;
	}

// ---- fences: atomic references (a sync file's handle drops its own without GpuLock); iDone/iResult under GpuLock
static SFence* NewFence(TBool aDone)
	{
	SFence* f = (SFence*)Kern::AllocZ(sizeof(SFence));
	if (f)
		f->iRefs = 1, f->iDone = aDone;
	return f;
	}
static void FenceRef(SFence* aF) { __e32_atomic_add_ord32(&aF->iRefs, 1); }
static void FenceUnref(SFence* aF)
	{
	if (aF && __e32_atomic_add_ord32(&aF->iRefs, 0xffffffffu) == 1)
		Kern::Free(aF);
	}

// ---- handle tables
static TInt TablePut(STable& aT, TAny* aP)					// the lowest free handle (>= 1)
	{
	TInt i = 0;
	while (i < aT.iMax && aT.iSlot[i])
		++i;
	if (i == aT.iMax)
		{
		TInt n = aT.iMax ? aT.iMax * 2 : 16;
		TAny** s = (TAny**)Kern::AllocZ(n * sizeof(TAny*));
		if (!s)
			return KErrNoMemory;
		if (aT.iMax)
			memcpy(s, aT.iSlot, aT.iMax * sizeof(TAny*));
		Kern::Free(aT.iSlot);
		aT.iSlot = s;
		aT.iMax = n;
		}
	aT.iSlot[i] = aP;
	return i + 1;
	}
static TAny* TableGet(const STable& aT, TUint32 aH) { return aH && aH <= (TUint32)aT.iMax ? aT.iSlot[aH - 1] : NULL; }
static TAny* TableTake(STable& aT, TUint32 aH)
	{
	TAny* p = TableGet(aT, aH);
	if (p)
		aT.iSlot[aH - 1] = NULL;
	return p;
	}

// ---- buffers and their GPU addresses
static void BoUnref(SBo* aB)
	{
	if (--aB->iRefs)
		return;
	for (SBo** p = &Bos; *p; p = &(*p)->iNext)
		if (*p == aB)
			{
			*p = aB->iNext;
			break;
			}
	Kern::ChunkClose(aB->iChunk);							// user handles (GET_OFFSET, EXPORT) keep the pages until closed
	Kern::Free(aB);
	}

// first fit in the context's range; aPrev: the map to link after (NULL: the head)
static TInt VaAlloc(SCtx* aC, TUint32 aSize, TUint64& aIova, SMap*& aPrev)
	{
	TUint64 va = aC->iVaStart;
	aPrev = NULL;
	for (SMap* m = aC->iMaps; m; m = m->iNext)
		{
		if (va + aSize <= m->iIova)
			break;
		if (m->iIova + m->iBo->iSize > va)
			va = m->iIova + m->iBo->iSize;
		aPrev = m;
		}
	if (va + aSize > aC->iVaEnd)
		return KErrNoMemory;
	aIova = va;
	return KErrNone;
	}

static TInt MapBo(SCtx* aC, SBo* aB, SMap*& aMap)
	{
	SMap* m = (SMap*)Kern::AllocZ(sizeof(SMap));
	if (!m)
		return KErrNoMemory;
	SMap* prev;
	TInt r = VaAlloc(aC, aB->iSize, m->iIova, prev);
	if (r == KErrNone)
		r = NeoGpuHw_Map(aC->iAs, m->iIova, aB->iPhys, aB->iSize, aB->iFlags);
	if (r != KErrNone)
		{
		Kern::Free(m);
		return r;
		}
	m->iBo = aB;
	m->iRefs = 1;
	++aB->iRefs;
	SMap** at = prev ? &prev->iNext : &aC->iMaps;
	m->iNext = *at;
	*at = m;
	aMap = m;
	return KErrNone;
	}

static void MapUnref(SCtx* aC, SMap* aM)
	{
	if (--aM->iRefs)
		return;
	NeoGpuHw_Unmap(aC->iAs, aM->iIova, aM->iBo->iSize);
	for (SMap** p = &aC->iMaps; *p; p = &(*p)->iNext)
		if (*p == aM)
			{
			*p = aM->iNext;
			break;
			}
	BoUnref(aM->iBo);
	Kern::Free(aM);
	}

// ---- queues and contexts
static void QueueUnref(SQueue* aQ)
	{
	if (!--aQ->iRefs)
		Kern::Free(aQ);
	}
static SQueue* FindQueue(SCtx* aC, TUint32 aId)
	{
	SQueue* q = aC->iQueues;
	while (q && q->iId != aId)
		q = q->iNext;
	return q;
	}
static SQueue* NewQueue(SCtx* aC, TUint32 aId, TUint32 aPrio, TUint32 aFlags)
	{
	SQueue* q = (SQueue*)Kern::AllocZ(sizeof(SQueue));
	if (q)
		{
		q->iId = aId, q->iPrio = aPrio, q->iFlags = aFlags, q->iRefs = 1;
		q->iNext = aC->iQueues;
		aC->iQueues = q;
		}
	return q;
	}
static void CtxUnref(SCtx* aC)
	{
	if (--aC->iRefs)
		return;
	NeoGpuHw_AsDestroy(aC->iAs);							// the handles and the jobs are gone, so are the maps
	Kern::Free(aC->iBos.iSlot);
	Kern::Free(aC->iSyncobjs.iSlot);
	Kern::Free(aC);
	}

// ---- sync objects: (point, fence) links, ascending; point 0 is binary. As a dma-fence-chain, a point is signaled
// when its link (the first at or after it) and every link before it are.
static void ClearPoints(SSyncobj* aS)
	{
	while (SPoint* p = aS->iPoints)
		{
		aS->iPoints = p->iNext;
		FenceUnref(p->iFence);
		Kern::Free(p);
		}
	}
static void SyncobjUnref(SSyncobj* aS)
	{
	if (--aS->iRefs)
		return;
	ClearPoints(aS);
	Kern::Free(aS);
	}
static void Prune(SSyncobj* aS)								// signaled links at the front but the last
	{
	SPoint* p;
	while ((p = aS->iPoints) != NULL && p->iNext && p->iFence->iDone)
		{
		if (p->iPoint > aS->iDone)
			aS->iDone = p->iPoint;
		aS->iPoints = p->iNext;
		FenceUnref(p->iFence);
		Kern::Free(p);
		}
	}
enum TPointState { ENoFence, EPending, ESignaled };
static TPointState State(const SSyncobj* aS, TUint64 aPoint)
	{
	if (aPoint && aPoint <= aS->iDone)
		return ESignaled;
	if (!aS->iPoints)
		return ENoFence;
	TPointState st = ESignaled;
	for (SPoint* p = aS->iPoints; p; p = p->iNext)
		{
		if (!p->iFence->iDone)
			st = EPending;
		if (aPoint && p->iPoint >= aPoint)
			return st;
		}
	return aPoint ? ENoFence : st;
	}
static TInt Deps(const SSyncobj* aS, TUint64 aPoint, SFence** aDeps)	// the fences aPoint waits for (aDeps NULL: count)
	{
	TInt n = 0;
	if (aPoint && aPoint <= aS->iDone)
		return 0;
	for (SPoint* p = aS->iPoints; p; p = p->iNext)
		{
		if (!p->iFence->iDone)
			{
			if (aDeps)
				FenceRef(p->iFence), aDeps[n] = p->iFence;
			++n;
			}
		if (aPoint && p->iPoint >= aPoint)
			break;
		}
	return n;
	}
static TUint64 LastPoint(const SSyncobj* aS)
	{
	SPoint* p = aS->iPoints;
	if (!p)
		return aS->iDone;
	while (p->iNext)
		p = p->iNext;
	return p->iPoint;
	}
static TUint64 SignaledPoint(const SSyncobj* aS)			// SYNCOBJ_QUERY: the highest point done, with all before it
	{
	TUint64 v = aS->iDone;
	for (SPoint* p = aS->iPoints; p && p->iFence->iDone; p = p->iNext)
		if (p->iPoint > v)
			v = p->iPoint;
	return v;
	}
// aF at aPoint, in a node the caller allocated: point 0 replaces every link (binary); a timeline point (> LastPoint,
// checked by the caller) goes last
static void Attach(SSyncobj* aS, SPoint* aNode, TUint64 aPoint, SFence* aF)
	{
	if (!aPoint)
		ClearPoints(aS);
	FenceRef(aF);
	aNode->iNext = NULL;
	aNode->iPoint = aPoint;
	aNode->iFence = aF;
	SPoint** at = &aS->iPoints;
	while (*at)
		at = &(*at)->iNext;
	*at = aNode;
	Prune(aS);
	}
static void ResetSyncobj(SSyncobj* aS)
	{
	ClearPoints(aS);
	aS->iDone = 0;
	}

// ---- jobs
static void RetireLocked(SJob* aJ, TInt aResult)
	{
	SQueue* q = aJ->iQueue;
	for (SJob** p = &q->iJobs; *p; p = &(*p)->iNext)
		if (*p == aJ)
			{
			*p = aJ->iNext;
			break;
			}
	q->iRetired = q->iJobs ? q->iJobs->iSeqno - 1 : q->iSeqno;	// in order, even when a refused job leaves early
	if (aResult != KErrNone && aResult != KErrCancel)
		{
		++q->iFaults;
		++Faults;
		q->iFaultSeq = aJ->iSeqno;
		}
	aJ->iFence->iResult = aResult;
	aJ->iFence->iDone = ETrue;
	FenceUnref(aJ->iFence);
	for (TInt i = 0; i < aJ->iNrMaps; ++i)
		{
		SBo* b = aJ->iMaps[i]->iBo;
		if (aJ->iWrites[i])
			--b->iWriters;
		else
			--b->iReaders;
		MapUnref(aJ->iCtx, aJ->iMaps[i]);
		}
	for (TInt i = 0; i < aJ->iNrDeps; ++i)
		FenceUnref(aJ->iDeps[i]);
	Kern::Free(aJ->iMaps);
	Kern::Free(aJ->iWrites);
	Kern::Free(aJ->iCmds);
	Kern::Free(aJ->iDeps);
	QueueUnref(q);
	CtxUnref(aJ->iCtx);
	Kern::Free(aJ);
	}

static TBool Ready(const SJob* aJ)
	{
	for (TInt i = 0; i < aJ->iNrDeps; ++i)
		if (!aJ->iDeps[i]->iDone)
			return EFalse;
	return ETrue;
	}

static TInt Dispatch(SJob* aJ)								// to the hardware; a refusal fails the job
	{
	TNeoGpuHwJob h = { aJ->iCtx->iAs, aJ->iQueue->iId, aJ->iQueue->iPrio, aJ->iSeqno, aJ->iCmds, aJ->iNrCmds, aJ };
	TInt r = NeoGpuHw_Submit(h);
	if (r == KErrNone)
		aJ->iRunning = ETrue;
	else
		RetireLocked(aJ, r);
	return r;
	}

static TBool RunQueue(SQueue* aQ)							// ETrue if a job was refused (its fence changed)
	{
	TBool failed = EFalse;
	for (SJob* j = aQ->iJobs; j; )
		{
		SJob* next = j->iNext;								// the later jobs hold the queue
		if (!j->iRunning)
			{
			if (!Ready(j))
				break;
			failed |= Dispatch(j) != KErrNone;
			}
		j = next;
		}
	return failed;
	}

// ---- waits
static TInt Check(SWaiter* aW)
	{
	switch (aW->iKind)
		{
	case EWaitFence:
		if ((TInt)(aW->iQueue->iRetired - aW->iSeqno) < 0)
			return KErrNotReady;
		// shortcut: only a queue's last fault answers KErrAbort; a list of faulted seqnos if Mesa needs older ones
		return aW->iSeqno && aW->iSeqno == aW->iQueue->iFaultSeq ? KErrAbort : KErrNone;
	case EWaitBo:
		return aW->iBo->iWriters || ((aW->iOp & KNeoGpuPrepWrite) && aW->iBo->iReaders) ? KErrNotReady : KErrNone;
	default:
		{
		TInt done = 0, first = -1;
		for (TInt i = 0; i < aW->iCount; ++i)
			{
			TPointState s = State(aW->iObjs[i], aW->iPoints[i]);
			if ((aW->iFlags & KNeoGpuWaitAvailable) ? s != ENoFence : s == ESignaled)
				{
				++done;
				if (first < 0)
					first = i;
				}
			}
		if (first < 0 || ((aW->iFlags & KNeoGpuWaitAll) && done < aW->iCount))
			return KErrNotReady;
		aW->iFirst = first;
		return KErrNone;
		}
		}
	}

static void Release(SWaiter* aW)							// drop what the wait holds
	{
	if (aW->iQueue)
		QueueUnref(aW->iQueue);
	if (aW->iBo)
		BoUnref(aW->iBo);
	for (TInt i = 0; i < aW->iCount; ++i)
		SyncobjUnref(aW->iObjs[i]);
	Kern::Free(aW->iObjs);
	Kern::Free(aW->iPoints);
	aW->iQueue = NULL, aW->iBo = NULL, aW->iObjs = NULL, aW->iPoints = NULL, aW->iCount = 0;
	}

static void Complete(SWaiter* aW, TInt aResult)				// aW unlinked
	{
	Release(aW);
	if (NFastSemaphore* s = aW->iSem)
		{
		aW->iResult = aResult;
		NKern::FSSignal(s);									// aW (the waiter's stack) is not touched after this
		return;
		}
	TBool alive = aW->iThread->iExitType == EExitPending;	// a dead process's channel cancels it: nothing to write
	if (alive && aW->iReq == ENeoGpuNotifySyncobj && aResult == KErrNone)
		Kern::ThreadRawWrite(aW->iThread, (TAny*)(aW->iUser + _FOFF(TNeoGpuSyncobjWait, iFirstSignaled)), &aW->iFirst,
			sizeof(aW->iFirst));
	if (alive)
		Kern::RequestComplete(aW->iThread, aW->iStatus, aResult);
	aW->iThread->Close(NULL);
	Kern::Free(aW);
	}

// after any change: start the jobs that became ready, finish the waits that are satisfied or timed out, re-arm the timer
static void Kick()
	{
	for (TBool again = ETrue; again; )
		{
		again = EFalse;
		for (SCtx* c = Ctxs; c; c = c->iNext)
			for (SQueue* q = c->iQueues; q; q = q->iNext)
				again |= RunQueue(q);
		}
	TUint32 now = NKern::TickCount();
	TBool timed = EFalse;
	TInt next = 0;
	for (SWaiter** p = &Waiters; *p; )
		{
		SWaiter* w = *p;
		TInt r = Check(w);
		if (r == KErrNotReady && w->iTimed && (TInt)(now - w->iDeadline) >= 0)
			r = KErrTimedOut;
		if (r != KErrNotReady)
			{
			*p = w->iNext;
			Complete(w, r);
			continue;
			}
		if (w->iTimed && (!timed || (TInt)(w->iDeadline - now) < next))
			timed = ETrue, next = (TInt)(w->iDeadline - now);
		p = &w->iNext;
		}
	Timer.Cancel();
	if (timed)
		Timer.OneShot(next > 0 ? next : 1, TimerDfc);
	}

static void TimerDfcFn(TAny*)
	{
	NKern::ThreadEnterCS();
	Kern::MutexWait(*GpuLock);
	Kick();
	Kern::MutexSignal(*GpuLock);
	NKern::ThreadLeaveCS();
	}

void NeoGpu_Retire(TAny* aCookie, TInt aResult)
	{
	NKern::ThreadEnterCS();
	Kern::MutexWait(*GpuLock);
	RetireLocked((SJob*)aCookie, aResult);
	Kick();
	Kern::MutexSignal(*GpuLock);
	NKern::ThreadLeaveCS();
	}

static void Arm(SWaiter& aW, TInt64 aNs)					// a relative timeout (> 0) as a deadline
	{
	TUint64 period = NKern::TickPeriod();					// us
	TUint64 ticks = (((TUint64)aNs + 999) / 1000 + period - 1) / period;
	aW.iTimed = ticks < 0x40000000;							// longer (days): no deadline
	aW.iDeadline = NKern::TickCount() + (TUint32)ticks + 1;	// + 1: the current tick is part gone
	}

// lock held; aW (on the caller's stack) filled in, holding its references. Blocks in the critical section, so a kill
// waits for the end of the wait. shortcut: uninterruptible blocking waits; GX5's hang recovery bounds them on the GPU
static TInt Block(SWaiter& aW, TInt64 aTimeoutNs)
	{
	TInt r = Check(&aW);
	if (r != KErrNotReady || aTimeoutNs <= 0)
		{
		Release(&aW);
		return r == KErrNotReady ? KErrTimedOut : r;
		}
	NFastSemaphore sem(NKern::CurrentThread());
	aW.iSem = &sem;
	Arm(aW, aTimeoutNs);
	aW.iNext = Waiters;
	Waiters = &aW;
	Kick();
	Kern::MutexSignal(*GpuLock);
	NKern::FSWait(&sem);
	Kern::MutexWait(*GpuLock);
	return aW.iResult;
	}

static void Start(SWaiter* aW, TInt64 aTimeoutNs)			// lock held: an asynchronous wait, done now or queued
	{
	TInt r = Check(aW);
	if (r == KErrNotReady && aTimeoutNs <= 0)
		r = KErrTimedOut;
	if (r != KErrNotReady)
		{
		Complete(aW, r);
		return;
		}
	Arm(*aW, aTimeoutNs);
	aW->iNext = Waiters;
	Waiters = aW;
	Kick();
	}

static void CancelLocked(SCtx* aC, TUint aMask, TInt aResult)	// aMask ~0: every wait of the context
	{
	for (SWaiter** p = &Waiters; *p; )
		{
		SWaiter* w = *p;
		TUint bit = w->iSem ? 0 : w->iReq == ENeoGpuNotifyFence ? KNeoGpuCancelFence : KNeoGpuCancelSyncobj;
		if (w->iCtx == aC && (aMask == ~0u || (aMask & bit)))
			{
			*p = w->iNext;
			Complete(w, aResult);
			}
		else
			p = &w->iNext;
		}
	}

static TInt FenceWaiter(SCtx* aC, SWaiter& aW, const TNeoGpuWait& aWait)
	{
	SQueue* q = FindQueue(aC, aWait.iQueueId);
	if (!q)
		return KErrNotFound;
	if ((TInt)(aWait.iFence - q->iSeqno) > 0)
		return KErrArgument;								// never submitted
	aW.iCtx = aC, aW.iKind = EWaitFence, aW.iQueue = q, aW.iSeqno = aWait.iFence;
	++q->iRefs;
	return KErrNone;
	}

// aHandles/aPoints: kernel copies (aPoints NULL: all 0)
static TInt SyncobjWaiter(SCtx* aC, SWaiter& aW, const TUint32* aHandles, const TUint64* aPoints, TUint32 aCount,
	TUint32 aFlags)
	{
	if (!aCount || aCount > KMaxSyncobjs || (aFlags & ~KWaitFlags))
		return KErrArgument;
	SSyncobj** objs = (SSyncobj**)Kern::Alloc(aCount * sizeof(SSyncobj*));
	TUint64* pts = (TUint64*)Kern::Alloc(aCount * sizeof(TUint64));
	TInt r = objs && pts ? KErrNone : KErrNoMemory, n = 0;
	for (; r == KErrNone && n < (TInt)aCount; ++n)
		{
		SSyncobj* s = (SSyncobj*)TableGet(aC->iSyncobjs, aHandles[n]);
		pts[n] = aPoints ? aPoints[n] : 0;
		if (!s)
			r = KErrBadHandle;
		else if (!(aFlags & KNeoGpuWaitForSubmit) && State(s, pts[n]) == ENoFence)
			r = KErrArgument;								// drm's -EINVAL: nothing submitted to wait for
		else
			++s->iRefs, objs[n] = s;
		}
	if (r != KErrNone)
		{
		for (TInt i = 0; i < n - 1; ++i)
			SyncobjUnref(objs[i]);
		Kern::Free(objs);
		Kern::Free(pts);
		return r;
		}
	aW.iCtx = aC, aW.iKind = EWaitSyncobj, aW.iObjs = objs, aW.iPoints = pts, aW.iCount = aCount, aW.iFlags = aFlags;
	return KErrNone;
	}

// ---- the ops (lock held)
static void BoSync(const SBo* aB, TUint32 aOffset, TUint32 aStride, TUint32 aBytes, TUint32 aRows, TBool aInvalidate);

static TInt GemNew(SCtx* aC, TNeoGpuGemNew& aN)
	{
	TUint32 cache = aN.iFlags & KCacheMask;
	if ((aN.iFlags & ~KBoFlags) || (cache != KNeoGpuBoCached && cache != KNeoGpuBoWc && cache != KNeoGpuBoUncached
		&& cache != KNeoGpuBoCachedCoherent) || !aN.iSize || aN.iSize > KMaxBoSize)
		return KErrArgument;
	if (cache == KNeoGpuBoCachedCoherent)
		return KErrNotSupported;							// the Adreno doesn't snoop (neo_gpu.h): CACHED, maintained, instead
	TUint32 size = ((TUint32)aN.iSize + 0xfff) & ~0xfffu;
	SBo* b = (SBo*)Kern::AllocZ(sizeof(SBo));
	if (!b)
		return KErrNoMemory;
	TChunkCreateInfo info;
	info.iType = TChunkCreateInfo::ESharedKernelMultiple;
	info.iMaxSize = size;
	info.iMapAttr = cache == KNeoGpuBoCached ? EMapAttrCachedMax : EMapAttrBufferedNC;	// the CPU's and the user's mappings
	info.iOwnsMemory = ETrue;
	TUint32 attr = 0;
	SMap* m = NULL;
	TInt r = Kern::ChunkCreate(info, b->iChunk, b->iKern, attr);
	if (r == KErrNone)
		r = Kern::ChunkCommitContiguous(b->iChunk, 0, size, b->iPhys);
	if (r == KErrNone)
		{
		memclr((TAny*)b->iKern, size);
		b->iSize = size;
		b->iFlags = aN.iFlags;
		BoSync(b, 0, size, size, 1, EFalse);				// GL5: no dirty zero may land on the GPU's writes later
		r = MapBo(aC, b, m);
		}
	TInt h = r == KErrNone ? TablePut(aC->iBos, m) : r;
	if (h < 0)
		{
		if (m)
			MapUnref(aC, m);								// frees the buffer too
		else
			{
			if (b->iChunk)
				Kern::ChunkClose(b->iChunk);
			Kern::Free(b);
			}
		return h;
		}
	b->iNext = Bos;
	Bos = b;
	m->iHandle = h;
	aN.iHandle = h;
	return KErrNone;
	}

static TInt GemInfo(SCtx* aC, TNeoGpuGemInfo& aI)
	{
	SMap* m = (SMap*)TableGet(aC->iBos, aI.iHandle);
	if (!m)
		return KErrBadHandle;
	switch (aI.iInfo)
		{
	case ENeoGpuInfoGetOffset:								// a new chunk handle, the caller's to close
		{
		TInt h = Kern::MakeHandleAndOpen(NULL, m->iBo->iChunk, EOwnerProcess);
		if (h < 0)
			return h;
		aI.iValue = h;
		return KErrNone;
		}
	case ENeoGpuInfoGetIova:
		aI.iValue = m->iIova;
		return KErrNone;
	case ENeoGpuInfoGetFlags:
		aI.iValue = m->iBo->iFlags;
		return KErrNone;
	case ENeoGpuInfoSetName:								// debug names: accepted, not kept
		return KErrNone;
	case ENeoGpuInfoGetName:
		aI.iLen = 0;
		return KErrNone;
	case ENeoGpuInfoSetIova:								// the kernel places buffers (no user VA management in v1)
	case ENeoGpuInfoSetMetadata:
	case ENeoGpuInfoGetMetadata:
		return KErrNotSupported;
		}
	return KErrArgument;
	}

// GX8: clean (or clean + invalidate) rows of a buffer's kernel mapping to the point of coherency, one DSB at the end
static void DcRows(TLinAddr aBase, TUint32 aStride, TUint32 aBytes, TUint32 aRows, TBool aInvalidate)
	{
	TUint64 ctr;
	__asm__ __volatile__("mrs %0, ctr_el0" : "=r"(ctr));
	const TLinAddr line = 4u << ((ctr >> 16) & 0xf);		// DminLine
	if (aBytes == aStride)									// whole rows: one range
		aBytes *= aRows, aRows = 1;
	for (TUint32 y = 0; y < aRows; ++y)
		{
		TLinAddr a = (aBase + y * aStride) & ~(line - 1), end = aBase + y * aStride + aBytes;
		for (; a < end; a += line)
			{
			if (aInvalidate)
				__asm__ __volatile__("dc civac, %0" :: "r"((TUint64)a) : "memory");
			else
				__asm__ __volatile__("dc cvac, %0" :: "r"((TUint64)a) : "memory");
			}
		}
	__asm__ __volatile__("dsb sy" ::: "memory");
	}

static void BoSync(const SBo* aB, TUint32 aOffset, TUint32 aStride, TUint32 aBytes, TUint32 aRows, TBool aInvalidate)
	{
	if (BoCached(aB) && aBytes && aRows)					// write-combined buffers need nothing
		DcRows(aB->iKern + aOffset, aStride, aBytes, aRows, aInvalidate);
	}

// GX8: a contiguous shared chunk the driver didn't make (a NeoDisplay buffer), as a cached buffer of its own
static TInt ForeignBo(DChunk* aChunk, SBo*& aB)
	{
	TLinAddr kern = 0;
	TUint32 attr = 0, phys = 0, size = (TUint32)aChunk->MaxSize();
	if (!size || size > KMaxBoSize || (size & 0xfff))
		return KErrArgument;
	TInt r = Kern::ChunkPhysicalAddress(aChunk, 0, size, kern, attr, phys);
	if (r != KErrNone)
		return r > 0 ? KErrNotSupported : r;				// 1: not contiguous
	SBo* b = (SBo*)Kern::AllocZ(sizeof(SBo));
	if (!b)
		return KErrNoMemory;
	if ((r = aChunk->Open()) != KErrNone)					// ours, closed by BoUnref; the owner keeps its own
		{
		Kern::Free(b);
		return r;
		}
	b->iChunk = aChunk, b->iKern = kern, b->iPhys = phys, b->iSize = size;
	b->iFlags = KNeoGpuBoCached | KBoForeign;
	b->iNext = Bos;
	Bos = b;
	aB = b;
	return KErrNone;
	}

static TInt GemImport(SCtx* aC, DChunk* aChunk, TUint32& aHandle)
	{
	SBo* b = Bos;
	while (b && b->iChunk != aChunk)
		b = b->iNext;
	TBool made = EFalse;
	if (!b)
		{
		TInt r = ForeignBo(aChunk, b);						// not a NeoGpu buffer: a contiguous chunk, else KErrArgument
		if (r != KErrNone)
			return r == KErrNotFound ? KErrArgument : r;
		made = ETrue;
		}
	for (SMap* m = aC->iMaps; m; m = m->iNext)
		if (m->iBo == b && m->iHandle)
			{
			aHandle = m->iHandle;							// drm prime: the handle this channel already has
			return KErrNone;
			}
	SMap* m = NULL;
	TInt r = MapBo(aC, b, m);
	TInt h = r == KErrNone ? TablePut(aC->iBos, m) : r;
	if (h < 0)
		{
		if (m)
			MapUnref(aC, m);								// frees a foreign one made here too (its only ref)
		else if (made)
			{
			++b->iRefs;
			BoUnref(b);
			}
		return h;
		}
	m->iHandle = aHandle = h;
	return KErrNone;
	}

// SUBMIT: every handle and range checked before anything changes. aIn/aOut: the sync object refs (NULL: none)
static TInt Submit(SCtx* aC, TNeoGpuSubmit& aS, const TNeoGpuSubmitBo* aBos, const TNeoGpuSubmitCmd* aCmds,
	const TUint8* aIn, const TUint8* aOut)
	{
	SQueue* q = FindQueue(aC, aS.iQueueId);
	if (!q)
		return KErrNotFound;
	TInt nBos = aS.iNrBos, nCmds = aS.iNrCmds, nIn = aIn ? aS.iNrInSyncobjs : 0, nOut = aOut ? aS.iNrOutSyncobjs : 0;
	TUint32 stride = aS.iSyncobjStride;
	if (!++aC->iMark)
		++aC->iMark;
	SJob* j = (SJob*)Kern::AllocZ(sizeof(SJob));
	SPoint** nodes = nOut ? (SPoint**)Kern::AllocZ(nOut * sizeof(SPoint*)) : NULL;
	TInt r = j && (!nOut || nodes) ? KErrNone : KErrNoMemory;
	if (r == KErrNone && nBos)
		{
		j->iMaps = (SMap**)Kern::Alloc(nBos * sizeof(SMap*));
		j->iWrites = (TUint8*)Kern::Alloc(nBos);
		r = j->iMaps && j->iWrites ? KErrNone : KErrNoMemory;
		}
	if (r == KErrNone && nCmds && !(j->iCmds = (TNeoGpuHwCmd*)Kern::Alloc(nCmds * sizeof(TNeoGpuHwCmd))))
		r = KErrNoMemory;
	for (TInt i = 0; r == KErrNone && i < nBos; ++i)
		{
		SMap* m = (SMap*)TableGet(aC->iBos, aBos[i].iHandle);
		if (!m)
			r = KErrBadHandle;
		else if (m->iMark == aC->iMark || (aBos[i].iFlags & ~KSubmitBoFlags))
			r = KErrArgument;								// twice on the list, or unknown flags
		else
			m->iMark = aC->iMark, j->iMaps[i] = m, j->iWrites[i] = (aBos[i].iFlags & KNeoGpuSubmitBoWrite) != 0;
		}
	for (TInt i = 0; r == KErrNone && i < nCmds; ++i)
		{
		const TNeoGpuSubmitCmd& c = aCmds[i];
		if (c.iType < KNeoGpuCmdBuf || c.iType > KNeoGpuCmdCtxRestore || c.iSubmitIdx >= (TUint32)nBos || c.iNrRelocs
			|| !c.iSize || ((c.iSize | c.iSubmitOffset) & 3)
			|| (TUint64)c.iSubmitOffset + c.iSize > j->iMaps[c.iSubmitIdx]->iBo->iSize)
			r = KErrArgument;
		else
			{
			j->iCmds[i].iIova = j->iMaps[c.iSubmitIdx]->iIova + c.iSubmitOffset;
			j->iCmds[i].iSize = c.iSize;
			j->iCmds[i].iType = c.iType;
			}
		}
	TInt nDeps = 0;
	for (TInt i = 0; r == KErrNone && i < nIn; ++i)
		{
		const TNeoGpuSyncobjRef& ref = *(const TNeoGpuSyncobjRef*)(aIn + i * stride);
		SSyncobj* s = (SSyncobj*)TableGet(aC->iSyncobjs, ref.iHandle);
		if (!s)
			r = KErrBadHandle;
		else if ((ref.iFlags & ~KNeoGpuSyncobjRefReset) || State(s, ref.iPoint) == ENoFence)
			r = KErrArgument;
		else
			nDeps += Deps(s, ref.iPoint, NULL);
		}
	for (TInt i = 0; r == KErrNone && i < nOut; ++i)
		{
		const TNeoGpuSyncobjRef& ref = *(const TNeoGpuSyncobjRef*)(aOut + i * stride);
		SSyncobj* s = (SSyncobj*)TableGet(aC->iSyncobjs, ref.iHandle);
		if (!s)
			r = KErrBadHandle;
		else if (ref.iFlags || (ref.iPoint && ref.iPoint <= LastPoint(s)))
			r = KErrArgument;								// timeline points only go up
		else if (!(nodes[i] = (SPoint*)Kern::AllocZ(sizeof(SPoint))))
			r = KErrNoMemory;
		}
	if (r == KErrNone && nDeps && !(j->iDeps = (SFence**)Kern::Alloc(nDeps * sizeof(SFence*))))
		r = KErrNoMemory;
	if (r == KErrNone && !(j->iFence = NewFence(EFalse)))
		r = KErrNoMemory;
	if (r != KErrNone)
		{
		for (TInt i = 0; i < nOut; ++i)
			Kern::Free(nodes[i]);
		Kern::Free(nodes);
		if (j)
			{
			Kern::Free(j->iMaps);
			Kern::Free(j->iWrites);
			Kern::Free(j->iCmds);
			Kern::Free(j->iDeps);
			Kern::Free(j);
			}
		return r;
		}
	// commit
	for (TInt i = 0; i < nIn; ++i)
		{
		const TNeoGpuSyncobjRef& ref = *(const TNeoGpuSyncobjRef*)(aIn + i * stride);
		j->iNrDeps += Deps((SSyncobj*)TableGet(aC->iSyncobjs, ref.iHandle), ref.iPoint, j->iDeps + j->iNrDeps);
		}
	for (TInt i = 0; i < nIn; ++i)							// after every fence is taken
		{
		const TNeoGpuSyncobjRef& ref = *(const TNeoGpuSyncobjRef*)(aIn + i * stride);
		if (ref.iFlags & KNeoGpuSyncobjRefReset)
			ResetSyncobj((SSyncobj*)TableGet(aC->iSyncobjs, ref.iHandle));
		}
	j->iCtx = aC;
	j->iQueue = q;
	j->iNrMaps = nBos;
	j->iNrCmds = nCmds;
	j->iSeqno = ++q->iSeqno;
	++q->iRefs;
	++aC->iRefs;
	for (TInt i = 0; i < nBos; ++i)
		{
		const SBo* b = j->iMaps[i]->iBo;
		if (!(b->iFlags & KBoForeign))						// GL5: a cached GEM_NEW buffer, the CPU's writes out first
			BoSync(b, 0, b->iSize, b->iSize, 1, EFalse);	// (imports keep GX8's rows: their owner cleans what it wrote)
		++j->iMaps[i]->iRefs;
		if (j->iWrites[i])
			++j->iMaps[i]->iBo->iWriters;
		else
			++j->iMaps[i]->iBo->iReaders;
		}
	for (TInt i = 0; i < nOut; ++i)
		{
		const TNeoGpuSyncobjRef& ref = *(const TNeoGpuSyncobjRef*)(aOut + i * stride);
		Attach((SSyncobj*)TableGet(aC->iSyncobjs, ref.iHandle), nodes[i], ref.iPoint, j->iFence);
		}
	Kern::Free(nodes);
	SJob** at = &q->iJobs;
	TBool first = ETrue;									// nothing ahead of it waits
	for (; *at; at = &(*at)->iNext)
		first = first && (*at)->iRunning;
	*at = j;
	aS.iFence = j->iSeqno;
	r = first && Ready(j) ? Dispatch(j) : KErrNone;			// the hardware's refusal (bonito before GX3) is the answer
	Kick();
	return r;
	}

class DNeoGpuSyncFile : public DObject						// a fence as a handle another process can import (sync_file)
	{
public:
	virtual ~DNeoGpuSyncFile() { FenceUnref(iFence); }
	SFence* iFence;
	};
static TAny* SyncFileVtbl;									// tells our objects from other handles' (set by the first export)

static TInt SyncobjCreate(SCtx* aC, TNeoGpuSyncobj& aO)
	{
	if (aO.iFlags & ~1u)
		return KErrArgument;
	SSyncobj* s = (SSyncobj*)Kern::AllocZ(sizeof(SSyncobj));
	SPoint* n = (aO.iFlags & 1) ? (SPoint*)Kern::AllocZ(sizeof(SPoint)) : NULL;
	SFence* f = n ? NewFence(ETrue) : NULL;
	TInt h = s && (!(aO.iFlags & 1) || f) ? TablePut(aC->iSyncobjs, s) : KErrNoMemory;
	if (h < 0)
		{
		Kern::Free(s);
		Kern::Free(n);
		FenceUnref(f);
		return h;
		}
	s->iRefs = 1;
	if (f)
		{
		Attach(s, n, 0, f);
		FenceUnref(f);
		}
	aO.iHandle = h;
	return KErrNone;
	}

// ---- the channel
class DNeoGpuChannel : public DLogicalChannelBase
	{
public:
	virtual ~DNeoGpuChannel();
	virtual TInt DoCreate(TInt aUnit, const TDesC8* aInfo, const TVersion& aVer);
	virtual TInt Request(TInt aReqNo, TAny* a1, TAny* a2);
private:
	TInt Control(TInt aFn, TAny* a1);
	TInt DoRequest(TInt aFn, TRequestStatus* aStatus, TAny* aArg);
	TInt SyncobjArray(TInt aFn, TAny* a1);
	TInt SyncobjWait(TAny* a1);
	TInt SubmitOp(TAny* a1);
	SCtx* iCtx;
	};

TInt DNeoGpuChannel::DoCreate(TInt, const TDesC8*, const TVersion& aVer)
	{
	if (!Kern::QueryVersionSupported(TVersion(KNeoGpuVersion, 0, 0), aVer))
		return KErrNotSupported;
	TInt r = NeoGpuHw_Probe();								// no GPU on this board: KErrNotSupported
	if (r != KErrNone)
		return r;
	if (!GpuLock)
		return KErrNotReady;
	NKern::ThreadEnterCS();
	SCtx* c = (SCtx*)Kern::AllocZ(sizeof(SCtx));
	TUint64 start, size;
	if (NeoGpuHw_Param(ENeoGpuParamVaStart, start) != KErrNone || NeoGpuHw_Param(ENeoGpuParamVaSize, size) != KErrNone)
		start = KVaStart, size = KVaSize;
	r = c ? KErrNone : KErrNoMemory;
	Kern::MutexWait(*GpuLock);
	if (r == KErrNone)
		r = NeoGpuHw_AsCreate(c->iAs);
	if (r == KErrNone)
		{
		c->iRefs = 1;
		c->iVaStart = start;
		c->iVaEnd = start + size;
		c->iNextQueue = 1;
		if (!NewQueue(c, 0, 0, 0))							// queue 0: msm's default
			{
			NeoGpuHw_AsDestroy(c->iAs);
			r = KErrNoMemory;
			}
		}
	if (r == KErrNone)
		{
		c->iNext = Ctxs;
		Ctxs = c;
		iCtx = c;
		}
	Kern::MutexSignal(*GpuLock);
	if (r != KErrNone)
		Kern::Free(c);
	NKern::ThreadLeaveCS();
	return r;
	}

// the channel's last handle closed (by the process, or its death): everything it holds goes; jobs on the hardware
// keep the context (address space, maps) until they retire
DNeoGpuChannel::~DNeoGpuChannel()
	{
	SCtx* c = iCtx;
	if (!c)
		return;
	NKern::ThreadEnterCS();
	Kern::MutexWait(*GpuLock);
	for (SCtx** p = &Ctxs; *p; p = &(*p)->iNext)
		if (*p == c)
			{
			*p = c->iNext;
			break;
			}
	CancelLocked(c, ~0u, KErrCancel);
	for (TInt i = 0; i < c->iSyncobjs.iMax; ++i)
		if (SSyncobj* s = (SSyncobj*)c->iSyncobjs.iSlot[i])
			c->iSyncobjs.iSlot[i] = NULL, SyncobjUnref(s);
	for (TInt i = 0; i < c->iBos.iMax; ++i)
		if (SMap* m = (SMap*)c->iBos.iSlot[i])
			c->iBos.iSlot[i] = NULL, m->iHandle = 0, MapUnref(c, m);
	while (SQueue* q = c->iQueues)
		{
		c->iQueues = q->iNext;
		for (SJob* j = q->iJobs; j; )						// the jobs still waiting for their in fences
			{
			SJob* next = j->iNext;
			if (!j->iRunning)
				RetireLocked(j, KErrCancel);
			j = next;
			}
		QueueUnref(q);
		}
	CtxUnref(c);
	Kick();													// other processes may wait for this one's fences
	Kern::MutexSignal(*GpuLock);
	NKern::ThreadLeaveCS();
	}

TInt DNeoGpuChannel::Request(TInt aReqNo, TAny* a1, TAny* a2)
	{
	if (aReqNo == ENeoGpuLoadFirmware)
		{
		if (!Kern::CurrentThreadHasCapability(ECapabilityCommDD, __PLATSEC_DIAGNOSTIC_STRING("NeoGpu firmware")))
			return KErrPermissionDenied;
		TNeoGpuFirmware f;
		TInt r = Get(a1, &f, sizeof(f));
		if (r == KErrNone)
			r = A64Mutex_Init(FwLock, FwLockInit, _L("NeoGpu"), KMutexOrdGeneral2);
		if (r != KErrNone)
			return r;
		NKern::ThreadEnterCS();
		Kern::MutexWait(*FwLock);
		r = LoadLocked(f);
		Kern::MutexSignal(*FwLock);
		NKern::ThreadLeaveCS();
		return r;
		}
	NKern::ThreadEnterCS();
	TInt r = KErrNone;
	if (aReqNo == KMaxTInt)									// DoCancel(mask)
		{
		Kern::MutexWait(*GpuLock);
		CancelLocked(iCtx, (TUint)(TLinAddr)a1, KErrCancel);
		Kern::MutexSignal(*GpuLock);
		}
	else if (aReqNo < 0)									// DoRequest: a1 = the status, a2 -> its two arguments
		{
		TRequestStatus* st = (TRequestStatus*)a1;
		TAny* args[2];
		r = Get(a2, args, sizeof(args));
		if (r == KErrNone)
			DoRequest(~aReqNo, st, args[0]);
		else
			Kern::RequestComplete(st, r);
		r = KErrNone;
		}
	else
		r = Control(aReqNo, a1);
	NKern::ThreadLeaveCS();
	return r;
	}

TInt DNeoGpuChannel::DoRequest(TInt aFn, TRequestStatus* aStatus, TAny* aArg)
	{
	TNeoGpuWait fw;
	TNeoGpuSyncobjWait sw;
	TAny* handles = NULL;
	TAny* points = NULL;
	TInt r = aFn == ENeoGpuNotifyFence ? Get(aArg, &fw, sizeof(fw))
		: aFn == ENeoGpuNotifySyncobj ? Get(aArg, &sw, sizeof(sw)) : KErrNotSupported;
	if (r == KErrNone && aFn == ENeoGpuNotifySyncobj)
		{
		r = sw.iCount && sw.iCount <= KMaxSyncobjs ? GetArray(sw.iHandles, sw.iCount, 4, handles) : KErrArgument;
		if (r == KErrNone && sw.iPoints)
			r = GetArray(sw.iPoints, sw.iCount, 8, points);
		}
	SWaiter* w = r == KErrNone ? (SWaiter*)Kern::AllocZ(sizeof(SWaiter)) : NULL;
	if (r == KErrNone && !w)
		r = KErrNoMemory;
	if (r == KErrNone)
		{
		Kern::MutexWait(*GpuLock);
		r = aFn == ENeoGpuNotifyFence ? FenceWaiter(iCtx, *w, fw)
			: SyncobjWaiter(iCtx, *w, (TUint32*)handles, (TUint64*)points, sw.iCount, sw.iFlags);
		if (r == KErrNone)
			{
			w->iThread = &Kern::CurrentThread();
			w->iThread->Open();
			w->iStatus = aStatus;
			w->iReq = aFn;
			w->iUser = (TLinAddr)aArg;
			Start(w, aFn == ENeoGpuNotifyFence ? fw.iTimeoutNs : sw.iTimeoutNs);
			w = NULL;
			}
		Kern::MutexSignal(*GpuLock);
		}
	Kern::Free(w);
	Kern::Free(handles);
	Kern::Free(points);
	if (r != KErrNone)
		Kern::RequestComplete(aStatus, r);
	return r;
	}

TInt DNeoGpuChannel::SubmitOp(TAny* a1)
	{
	TNeoGpuSubmit s;
	TInt r = Get(a1, &s, sizeof(s));
	if (r != KErrNone)
		return r;
	TBool in = (s.iFlags & KNeoGpuSubmitSyncobjIn) && s.iNrInSyncobjs;
	TBool out = (s.iFlags & KNeoGpuSubmitSyncobjOut) && s.iNrOutSyncobjs;
	if (s.iNrBos > KMaxBos || s.iNrCmds > KMaxCmds || (in && s.iNrInSyncobjs > KMaxSyncobjs)
		|| (out && s.iNrOutSyncobjs > KMaxSyncobjs)
		|| ((in || out) && (s.iSyncobjStride < sizeof(TNeoGpuSyncobjRef) || s.iSyncobjStride > KMaxStride
			|| (s.iSyncobjStride & 7))))
		return KErrArgument;
	TAny *bos = NULL, *cmds = NULL, *ins = NULL, *outs = NULL;
	r = GetArray(s.iBos, s.iNrBos, sizeof(TNeoGpuSubmitBo), bos);
	if (r == KErrNone)
		r = GetArray(s.iCmds, s.iNrCmds, sizeof(TNeoGpuSubmitCmd), cmds);
	if (r == KErrNone && in)
		r = GetArray(s.iInSyncobjs, s.iNrInSyncobjs, s.iSyncobjStride, ins);
	if (r == KErrNone && out)
		r = GetArray(s.iOutSyncobjs, s.iNrOutSyncobjs, s.iSyncobjStride, outs);
	if (r == KErrNone)
		{
		Kern::MutexWait(*GpuLock);
		r = Submit(iCtx, s, (TNeoGpuSubmitBo*)bos, (TNeoGpuSubmitCmd*)cmds, (TUint8*)ins, (TUint8*)outs);
		Kern::MutexSignal(*GpuLock);
		}
	Kern::Free(bos);
	Kern::Free(cmds);
	Kern::Free(ins);
	Kern::Free(outs);
	if (r == KErrNone)
		r = Put((TUint8*)a1 + _FOFF(TNeoGpuSubmit, iFence), &s.iFence, sizeof(s.iFence));
	return r;
	}

// RESET, SIGNAL, QUERY: a TNeoGpuSyncobjArray
TInt DNeoGpuChannel::SyncobjArray(TInt aFn, TAny* a1)
	{
	TNeoGpuSyncobjArray a;
	TInt r = Get(a1, &a, sizeof(a));
	if (r != KErrNone)
		return r;
	TUint32 okFlags = aFn == ENeoGpuSyncobjQuery ? KNeoGpuSyncobjQueryLastSubmitted : 0;
	if (!a.iCount || a.iCount > KMaxSyncobjs || (a.iFlags & ~okFlags) || (aFn == ENeoGpuSyncobjQuery && !a.iPoints))
		return KErrArgument;
	TAny *handles = NULL, *points = NULL;
	r = GetArray(a.iHandles, a.iCount, 4, handles);
	if (r == KErrNone && a.iPoints && aFn != ENeoGpuSyncobjReset)
		r = aFn == ENeoGpuSyncobjQuery ? ((points = Kern::AllocZ(a.iCount * 8)) != NULL ? KErrNone : KErrNoMemory)
			: GetArray(a.iPoints, a.iCount, 8, points);
	SPoint** nodes = r == KErrNone && aFn == ENeoGpuSyncobjSignal ? (SPoint**)Kern::AllocZ(a.iCount * sizeof(SPoint*))
		: NULL;
	SFence* f = nodes ? NewFence(ETrue) : NULL;
	if (r == KErrNone && aFn == ENeoGpuSyncobjSignal && !f)
		r = KErrNoMemory;
	for (TUint32 i = 0; r == KErrNone && nodes && i < a.iCount; ++i)
		if (!(nodes[i] = (SPoint*)Kern::AllocZ(sizeof(SPoint))))
			r = KErrNoMemory;
	TUint32* h = (TUint32*)handles;
	TUint64* pt = (TUint64*)points;
	if (r == KErrNone)
		{
		Kern::MutexWait(*GpuLock);
		for (TUint32 i = 0; r == KErrNone && i < a.iCount; ++i)
			{
			SSyncobj* s = (SSyncobj*)TableGet(iCtx->iSyncobjs, h[i]);
			if (!s)
				r = KErrBadHandle;
			else if (aFn == ENeoGpuSyncobjSignal && pt && pt[i] && pt[i] <= LastPoint(s))
				r = KErrArgument;
			}
		for (TUint32 i = 0; r == KErrNone && i < a.iCount; ++i)
			{
			SSyncobj* s = (SSyncobj*)TableGet(iCtx->iSyncobjs, h[i]);
			if (aFn == ENeoGpuSyncobjReset)
				ResetSyncobj(s);
			else if (aFn == ENeoGpuSyncobjSignal)
				Attach(s, nodes[i], pt ? pt[i] : 0, f), nodes[i] = NULL;
			else
				pt[i] = a.iFlags & KNeoGpuSyncobjQueryLastSubmitted ? LastPoint(s) : SignaledPoint(s);
			}
		if (r == KErrNone && aFn != ENeoGpuSyncobjQuery)
			Kick();
		Kern::MutexSignal(*GpuLock);
		}
	if (r == KErrNone && aFn == ENeoGpuSyncobjQuery)
		r = Put((TAny*)(TLinAddr)a.iPoints, pt, a.iCount * 8);
	for (TUint32 i = 0; nodes && i < a.iCount; ++i)
		Kern::Free(nodes[i]);
	Kern::Free(nodes);
	FenceUnref(f);
	Kern::Free(handles);
	Kern::Free(points);
	return r;
	}

TInt DNeoGpuChannel::SyncobjWait(TAny* a1)
	{
	TNeoGpuSyncobjWait sw;
	TInt r = Get(a1, &sw, sizeof(sw));
	if (r != KErrNone)
		return r;
	if (!sw.iCount || sw.iCount > KMaxSyncobjs)
		return KErrArgument;
	TAny *handles = NULL, *points = NULL;
	r = GetArray(sw.iHandles, sw.iCount, 4, handles);
	if (r == KErrNone && sw.iPoints)
		r = GetArray(sw.iPoints, sw.iCount, 8, points);
	SWaiter w;
	memclr(&w, sizeof(w));
	if (r == KErrNone)
		{
		Kern::MutexWait(*GpuLock);
		r = SyncobjWaiter(iCtx, w, (TUint32*)handles, (TUint64*)points, sw.iCount, sw.iFlags);
		if (r == KErrNone)
			r = Block(w, sw.iTimeoutNs);
		Kern::MutexSignal(*GpuLock);
		}
	Kern::Free(handles);
	Kern::Free(points);
	if (r == KErrNone)
		r = Put((TUint8*)a1 + _FOFF(TNeoGpuSyncobjWait, iFirstSignaled), &w.iFirst, sizeof(w.iFirst));
	return r;
	}

// the synchronous ops; in a critical section
TInt DNeoGpuChannel::Control(TInt aFn, TAny* a1)
	{
	SCtx* c = iCtx;
	TUint32 byValue = (TUint32)(TLinAddr)a1;
	TInt r = KErrNone;
	switch (aFn)
		{
	case ENeoGpuGetParam:
	case ENeoGpuSetParam:
		{
		TNeoGpuParam p;
		if ((r = Get(a1, &p, sizeof(p))) != KErrNone)		// iPipe ignored: 0x10 (MSM_PIPE_3D0) or 0, one GPU
			return r;
		if (aFn == ENeoGpuSetParam)							// COMM, CMDLINE, SYSPROF: accepted, ignored
			return p.iParam == ENeoGpuParamComm || p.iParam == ENeoGpuParamCmdline || p.iParam == ENeoGpuParamSysprof
				? KErrNone : KErrArgument;
		switch (p.iParam)
			{
		case ENeoGpuParamPriorities:
		case ENeoGpuParamPpPgtable:
			p.iValue = 1;
			break;
		case ENeoGpuParamFaults:
			p.iValue = Faults;
			break;
		case ENeoGpuParamSuspends:
			p.iValue = 0;
			break;
		case ENeoGpuParamVaStart:
			p.iValue = c->iVaStart;
			break;
		case ENeoGpuParamVaSize:
			p.iValue = c->iVaEnd - c->iVaStart;
			break;
		default:
			r = NeoGpuHw_Param(p.iParam, p.iValue);
			}
		return r == KErrNone ? Put(a1, &p, sizeof(p)) : r;
		}
	case ENeoGpuGemNew:
		{
		TNeoGpuGemNew n;
		if ((r = Get(a1, &n, sizeof(n))) != KErrNone)
			return r;
		Kern::MutexWait(*GpuLock);
		r = GemNew(c, n);
		Kern::MutexSignal(*GpuLock);
		return r == KErrNone ? Put(a1, &n, sizeof(n)) : r;
		}
	case ENeoGpuGemInfo:
		{
		TNeoGpuGemInfo i;
		if ((r = Get(a1, &i, sizeof(i))) != KErrNone)
			return r;
		Kern::MutexWait(*GpuLock);
		r = GemInfo(c, i);
		Kern::MutexSignal(*GpuLock);
		if (r == KErrNone && (r = Put(a1, &i, sizeof(i))) != KErrNone && i.iInfo == ENeoGpuInfoGetOffset)
			Kern::CloseHandle(NULL, (TInt)i.iValue);
		return r;
		}
	case ENeoGpuGemClose:
		{
		Kern::MutexWait(*GpuLock);
		SMap* m = (SMap*)TableTake(c->iBos, byValue);
		if (m)
			m->iHandle = 0, MapUnref(c, m);
		Kern::MutexSignal(*GpuLock);
		return m ? KErrNone : KErrBadHandle;
		}
	case ENeoGpuGemCpuPrep:
		{
		TNeoGpuCpuPrep p;
		if ((r = Get(a1, &p, sizeof(p))) != KErrNone)
			return r;
		if (p.iOp & ~(KNeoGpuPrepRead | KNeoGpuPrepWrite | KNeoGpuPrepNoSync))
			return KErrArgument;
		Kern::MutexWait(*GpuLock);
		SMap* m = (SMap*)TableGet(c->iBos, p.iHandle);
		if (!m)
			r = KErrBadHandle;
		else
			{
			SWaiter w;
			memclr(&w, sizeof(w));
			w.iCtx = c, w.iKind = EWaitBo, w.iBo = m->iBo, w.iOp = p.iOp;
			++m->iBo->iRefs;
			if (p.iOp & KNeoGpuPrepNoSync)
				{
				r = Check(&w) == KErrNone ? KErrNone : KErrInUse;	// msm's -EBUSY
				Release(&w);
				}
			else
				r = Block(w, p.iTimeoutNs);
			if (r == KErrNone)								// GX8, GL5: a cached buffer, before the CPU reads the GPU's writes
				BoSync(m->iBo, 0, m->iBo->iSize, m->iBo->iSize, 1, ETrue);
			}
		Kern::MutexSignal(*GpuLock);
		return r;
		}
	case ENeoGpuGemCpuFini:
		{
		Kern::MutexWait(*GpuLock);
		SMap* m = (SMap*)TableGet(c->iBos, byValue);
		if (m)												// GX8, GL5: a cached buffer, the CPU's writes out for the GPU
			BoSync(m->iBo, 0, m->iBo->iSize, m->iBo->iSize, 1, EFalse);
		Kern::MutexSignal(*GpuLock);
		return m ? KErrNone : KErrBadHandle;
		}
	case ENeoGpuGemSync:
		{
		TNeoGpuGemSync y;
		if ((r = Get(a1, &y, sizeof(y))) != KErrNone)
			return r;
		if (y.iOp != KNeoGpuSyncClean && y.iOp != KNeoGpuSyncFlush)
			return KErrArgument;
		Kern::MutexWait(*GpuLock);
		SMap* m = (SMap*)TableGet(c->iBos, y.iHandle);
		r = m ? KErrNone : KErrBadHandle;
		// rows inside the buffer, 64-bit so nothing wraps
		TUint64 end = y.iRows ? (TUint64)y.iOffset + (TUint64)(y.iRows - 1) * y.iStride + y.iBytes : 0;
		if (r == KErrNone && y.iRows && (end > m->iBo->iSize || (y.iRows > 1 && y.iBytes > y.iStride)))
			r = KErrArgument;
		if (r == KErrNone)
			BoSync(m->iBo, y.iOffset, y.iStride, y.iBytes, y.iRows, y.iOp == KNeoGpuSyncFlush);
		Kern::MutexSignal(*GpuLock);
		return r;
		}
	case ENeoGpuGemMadvise:
		{
		TNeoGpuMadvise m;
		if ((r = Get(a1, &m, sizeof(m))) != KErrNone)
			return r;
		Kern::MutexWait(*GpuLock);
		r = !TableGet(c->iBos, m.iHandle) ? KErrBadHandle : m.iMadv > 1 ? KErrArgument : KErrNone;
		Kern::MutexSignal(*GpuLock);
		m.iRetained = 1;									// no purging in v1
		return r == KErrNone ? Put(a1, &m, sizeof(m)) : r;
		}
	case ENeoGpuGemExport:
		{
		TNeoGpuShare s;
		if ((r = Get(a1, &s, sizeof(s))) != KErrNone)
			return r;
		Kern::MutexWait(*GpuLock);
		SMap* m = (SMap*)TableGet(c->iBos, s.iHandle);
		r = m ? Kern::MakeHandleAndOpen(NULL, m->iBo->iChunk, EOwnerProcess) : KErrBadHandle;
		Kern::MutexSignal(*GpuLock);
		if (r < 0)
			return r;
		s.iChunk = r;
		if ((r = Put(a1, &s, sizeof(s))) != KErrNone)
			Kern::CloseHandle(NULL, s.iChunk);
		return r;
		}
	case ENeoGpuGemImport:
		{
		TNeoGpuShare s;
		if ((r = Get(a1, &s, sizeof(s))) != KErrNone)
			return r;
		DChunk* ch = Kern::OpenSharedChunk(&Kern::CurrentThread(), s.iChunk, EFalse);
		if (!ch)
			return KErrBadHandle;
		Kern::MutexWait(*GpuLock);
		r = GemImport(c, ch, s.iHandle);
		Kern::MutexSignal(*GpuLock);
		Kern::ChunkClose(ch);
		return r == KErrNone ? Put(a1, &s, sizeof(s)) : r;
		}
	case ENeoGpuQueueNew:
		{
		TNeoGpuQueue q;
		if ((r = Get(a1, &q, sizeof(q))) != KErrNone)
			return r;
		if (q.iFlags & ~1u || q.iPrio >= 1)					// MSM_SUBMITQUEUE_ALLOW_PREEMPT; one priority (one ring)
			return KErrArgument;
		Kern::MutexWait(*GpuLock);
		SQueue* n = NewQueue(c, c->iNextQueue, q.iPrio, q.iFlags);
		if (n)
			q.iId = c->iNextQueue++;
		Kern::MutexSignal(*GpuLock);
		return n ? Put(a1, &q, sizeof(q)) : KErrNoMemory;
		}
	case ENeoGpuQueueClose:
		{
		if (!byValue)
			return KErrNotFound;							// queue 0 lives as long as the channel (msm's -ENOENT)
		Kern::MutexWait(*GpuLock);
		SQueue** p = &c->iQueues;
		while (*p && (*p)->iId != byValue)
			p = &(*p)->iNext;
		SQueue* q = *p;
		if (q)
			*p = q->iNext, QueueUnref(q);					// its jobs hold it until they retire
		Kern::MutexSignal(*GpuLock);
		return q ? KErrNone : KErrNotFound;
		}
	case ENeoGpuQueueQuery:
		{
		TNeoGpuQueueQuery q;
		if ((r = Get(a1, &q, sizeof(q))) != KErrNone)
			return r;
		if (q.iParam != 0)									// MSM_SUBMITQUEUE_PARAM_FAULTS
			return KErrArgument;
		Kern::MutexWait(*GpuLock);
		SQueue* sq = FindQueue(c, q.iId);
		TUint32 faults = sq ? sq->iFaults : 0;
		Kern::MutexSignal(*GpuLock);
		if (!sq)
			return KErrNotFound;
		if (q.iData && q.iLen)
			{
			if (q.iLen < sizeof(faults) || q.iData >> 32)
				return KErrArgument;
			if ((r = Put((TAny*)(TLinAddr)q.iData, &faults, sizeof(faults))) != KErrNone)
				return r;
			}
		q.iLen = sizeof(faults);
		return Put(a1, &q, sizeof(q));
		}
	case ENeoGpuSubmit:
		return SubmitOp(a1);
	case ENeoGpuWaitFence:
		{
		TNeoGpuWait fw;
		if ((r = Get(a1, &fw, sizeof(fw))) != KErrNone)
			return r;
		SWaiter w;
		memclr(&w, sizeof(w));
		Kern::MutexWait(*GpuLock);
		r = FenceWaiter(c, w, fw);
		if (r == KErrNone)
			r = Block(w, fw.iTimeoutNs);
		Kern::MutexSignal(*GpuLock);
		return r;
		}
	case ENeoGpuSyncobjCreate:
		{
		TNeoGpuSyncobj o;
		if ((r = Get(a1, &o, sizeof(o))) != KErrNone)
			return r;
		Kern::MutexWait(*GpuLock);
		r = SyncobjCreate(c, o);
		Kern::MutexSignal(*GpuLock);
		return r == KErrNone ? Put(a1, &o, sizeof(o)) : r;
		}
	case ENeoGpuSyncobjDestroy:
		{
		Kern::MutexWait(*GpuLock);
		SSyncobj* s = (SSyncobj*)TableTake(c->iSyncobjs, byValue);
		if (s)
			SyncobjUnref(s);								// a wait on it keeps it until it ends
		Kern::MutexSignal(*GpuLock);
		return s ? KErrNone : KErrBadHandle;
		}
	case ENeoGpuSyncobjReset:
	case ENeoGpuSyncobjSignal:
	case ENeoGpuSyncobjQuery:
		return SyncobjArray(aFn, a1);
	case ENeoGpuSyncobjWait:
		return SyncobjWait(a1);
	case ENeoGpuSyncobjExport:
		{
		TNeoGpuShare s;
		if ((r = Get(a1, &s, sizeof(s))) != KErrNone)
			return r;
		DNeoGpuSyncFile* file = new DNeoGpuSyncFile;
		if (!file)
			return KErrNoMemory;
		Kern::MutexWait(*GpuLock);
		SSyncobj* so = (SSyncobj*)TableGet(c->iSyncobjs, s.iHandle);
		SPoint* last = so ? so->iPoints : NULL;
		while (last && last->iNext)
			last = last->iNext;
		// shortcut: a timeline exports its last link's fence, not the whole chain; fine while one queue feeds it
		if (last)
			FenceRef(file->iFence = last->iFence);
		r = !so ? KErrBadHandle : !last ? KErrArgument : KErrNone;
		Kern::MutexSignal(*GpuLock);
		if (r == KErrNone)
			{
			SyncFileVtbl = *(TAny**)file;
			r = Kern::MakeHandleAndOpen(NULL, file, EOwnerProcess);
			}
		file->Close(NULL);									// the handle keeps it
		if (r < 0)
			return r;
		s.iChunk = r;
		if ((r = Put(a1, &s, sizeof(s))) != KErrNone)
			Kern::CloseHandle(NULL, s.iChunk);
		return r;
		}
	case ENeoGpuSyncobjImport:
		{
		TNeoGpuShare s;
		if ((r = Get(a1, &s, sizeof(s))) != KErrNone)
			return r;
		NKern::LockSystem();
		DObject* o = Kern::ObjectFromHandle(&Kern::CurrentThread(), s.iChunk, -1);
		if (o && (!SyncFileVtbl || *(TAny**)o != SyncFileVtbl || o->Open() != KErrNone))
			o = NULL;
		NKern::UnlockSystem();
		if (!o)
			return KErrBadHandle;
		TNeoGpuSyncobj n = { 0, 0 };
		SPoint* node = (SPoint*)Kern::AllocZ(sizeof(SPoint));
		Kern::MutexWait(*GpuLock);
		r = node ? SyncobjCreate(c, n) : KErrNoMemory;
		if (r == KErrNone)
			Attach((SSyncobj*)TableGet(c->iSyncobjs, n.iHandle), node, 0, ((DNeoGpuSyncFile*)o)->iFence), node = NULL;
		Kern::MutexSignal(*GpuLock);
		Kern::Free(node);
		o->Close(NULL);
		s.iHandle = n.iHandle;
		return r == KErrNone ? Put(a1, &s, sizeof(s)) : r;
		}
		}
	return KErrNotSupported;
	}

class DNeoGpuDevice : public DLogicalDevice
	{
public:
	DNeoGpuDevice() { iVersion = TVersion(KNeoGpuVersion, 0, 0); }
	virtual TInt Install() { return SetName(&KNeoGpuName); }
	virtual void GetCaps(TDes8& aDes) const { Kern::InfoCopy(aDes, (const TUint8*)&iVersion, sizeof(iVersion)); }
	virtual TInt Create(DLogicalChannelBase*& aChannel)
		{
		aChannel = new DNeoGpuChannel;
		return aChannel ? KErrNone : KErrNoMemory;
		}
	};

void A64StartGpu()
	{
	NKern::ThreadEnterCS();
	TInt r = Kern::MutexCreate(GpuLock, _L("NeoGpuLdd"), KMutexOrdGeneral2);
	if (r == KErrNone)
		r = Kern::DynamicDfcQCreate(DfcQ, 27, _L8("NeoGpu"));	// retires (the PDD) and timeouts
	if (r == KErrNone)
		TimerDfc.SetDfcQ(DfcQ);
	DLogicalDevice* ld = r == KErrNone ? new DNeoGpuDevice : NULL;
	if (r == KErrNone)
		r = ld ? Kern::InstallLogicalDevice(ld) : KErrNoMemory;
	if (ld && r != KErrNone)
		ld->Close(NULL);
	NKern::ThreadLeaveCS();
	Kern::Printf("[gpu] NeoGpu LDD -> %d (hardware %d)", r, NeoGpuHw_Probe());
	}

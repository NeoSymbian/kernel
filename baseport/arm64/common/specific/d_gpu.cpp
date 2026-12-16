// SPDX-License-Identifier: Apache-2.0
//
// d_gpu.cpp -- the NeoGpu LDD (docs hardware/gpu.md, uAPI neo_gpu.h), generic: one channel per process, installed at
// boot like the pipe LDD (a64_pipe.cpp). The board's GPU sits behind neo_gpu_hw.h; the weak defaults here say there
// is none, so on QEMU virt opening a channel fails with KErrNotSupported.
// GX1 slice: ENeoGpuLoadFirmware (the images kept in kernel memory; Start boots the GPU) and ENeoGpuGetParam. Every
// other op is KErrNotSupported until GX4.
#include <kernel/kern_priv.h>
#include "neo_gpu.h"
#include "neo_gpu_hw.h"
#include "a64_mutex.h"

__attribute__((weak)) TInt NeoGpuHw_Probe() { return KErrNotSupported; }
__attribute__((weak)) TInt NeoGpuHw_Start(const TNeoGpuFw&) { return KErrNotSupported; }
__attribute__((weak)) TInt NeoGpuHw_Param(TUint32, TUint64&) { return KErrNotSupported; }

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

class DNeoGpuChannel : public DLogicalChannelBase
	{
public:
	virtual TInt DoCreate(TInt aUnit, const TDesC8* aInfo, const TVersion& aVer);
	virtual TInt Request(TInt aReqNo, TAny* a1, TAny* a2);
	};

TInt DNeoGpuChannel::DoCreate(TInt, const TDesC8*, const TVersion& aVer)
	{
	if (!Kern::QueryVersionSupported(TVersion(KNeoGpuVersion, 0, 0), aVer))
		return KErrNotSupported;
	return NeoGpuHw_Probe();									// no GPU on this board: KErrNotSupported
	}

TInt DNeoGpuChannel::Request(TInt aReqNo, TAny* a1, TAny*)
	{
	if (aReqNo == KMaxTInt)										// DoCancel: nothing is ever pending in this slice
		return KErrNone;
	if (aReqNo < 0)												// DoRequest: a1 = the TRequestStatus
		{
		TRequestStatus* st = (TRequestStatus*)a1;
		Kern::RequestComplete(st, KErrNotSupported);
		return KErrNotSupported;
		}
	if (aReqNo == ENeoGpuGetParam)
		{
		TNeoGpuParam p;
		kumemget32(&p, a1, sizeof(p));							// iPipe ignored: 0x10 (MSM_PIPE_3D0) or 0, one GPU
		TInt r = NeoGpuHw_Param(p.iParam, p.iValue);
		if (r == KErrNone)
			kumemput32(a1, &p, sizeof(p));
		return r;
		}
	if (aReqNo == ENeoGpuLoadFirmware)
		{
		if (!Kern::CurrentThreadHasCapability(ECapabilityCommDD, __PLATSEC_DIAGNOSTIC_STRING("NeoGpu firmware")))
			return KErrPermissionDenied;
		TNeoGpuFirmware f;
		kumemget32(&f, a1, sizeof(f));
		TInt r = A64Mutex_Init(FwLock, FwLockInit, _L("NeoGpu"), KMutexOrdGeneral2);
		if (r != KErrNone)
			return r;
		NKern::ThreadEnterCS();
		Kern::MutexWait(*FwLock);
		r = LoadLocked(f);
		Kern::MutexSignal(*FwLock);
		NKern::ThreadLeaveCS();
		return r;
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
	DLogicalDevice* ld = new DNeoGpuDevice;
	TInt r = ld ? Kern::InstallLogicalDevice(ld) : KErrNoMemory;
	if (ld && r != KErrNone)
		ld->Close(NULL);
	NKern::ThreadLeaveCS();
	Kern::Printf("[gpu] NeoGpu LDD -> %d (hardware %d)", r, NeoGpuHw_Probe());
	}

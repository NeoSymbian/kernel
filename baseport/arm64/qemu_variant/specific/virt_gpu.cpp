// SPDX-License-Identifier: Apache-2.0
//
// virt_gpu.cpp -- the NeoGpu stub PDD for QEMU virt (docs hardware/gpu.md GX4): there is no GPU, so a submit runs
// nothing and its fence retires from a DFC on the LDD's queue, the same asynchronous path a real GPU's interrupt takes.
// That lets buffers, fences, sync objects and process-death cleanup run in CI (NEOGPU1 in e32-rs).
#include <kernel/kern_priv.h>
#include "neo_gpu.h"
#include "neo_gpu_hw.h"

const TInt KRing = 256;										// jobs in flight
static TAny* Ring[KRing];
static TInt Head, Count;
static NFastMutex RingLock;
static TInt Spaces;											// live address spaces
static TUint32 Mapped;										// bytes mapped, all spaces

static void RetireFn(TAny*)
	{
	for (;;)
		{
		NKern::FMWait(&RingLock);
		TAny* job = Count ? Ring[Head] : NULL;
		if (job)
			Head = (Head + 1) % KRing, --Count;
		NKern::FMSignal(&RingLock);
		if (!job)
			return;
		NeoGpu_Retire(job, KErrNone);
		}
	}
static TDfc RetireDfc(RetireFn, NULL, 1);
static TBool QueueSet;

TInt NeoGpuHw_Probe() { return KErrNone; }

TInt NeoGpuHw_Param(TUint32 aParam, TUint64& aValue)
	{
	switch (aParam)
		{
	case ENeoGpuParamGpuId:									// 0: no real GPU behind this channel
	case ENeoGpuParamChipId:
	case ENeoGpuParamGmemSize:
	case ENeoGpuParamGmemBase:
		aValue = 0;
		return KErrNone;
	case ENeoGpuParamTimestamp:
		aValue = NKern::FastCounter();
		return KErrNone;
		}
	return KErrNotSupported;
	}

TInt NeoGpuHw_AsCreate(TAny*& aAs)
	{
	aAs = &Spaces;
	++Spaces;
	return KErrNone;
	}

void NeoGpuHw_AsDestroy(TAny*) { --Spaces; }

TInt NeoGpuHw_Map(TAny*, TUint64 aIova, TUint32 aPhys, TUint32 aSize, TUint32)
	{
	if ((aIova | aPhys | aSize) & 0xfff)
		return KErrArgument;
	Mapped += aSize;
	return KErrNone;
	}

void NeoGpuHw_Unmap(TAny*, TUint64, TUint32 aSize) { Mapped -= aSize; }

TInt NeoGpuHw_Submit(const TNeoGpuHwJob& aJob)
	{
	if (!QueueSet)											// the LDD's queue exists once a channel is open
		RetireDfc.SetDfcQ(NeoGpu_DfcQ()), QueueSet = ETrue;
	NKern::FMWait(&RingLock);
	TBool full = Count == KRing;
	if (!full)
		Ring[(Head + Count++) % KRing] = aJob.iCookie;
	NKern::FMSignal(&RingLock);
	if (full)
		return KErrOverflow;
	RetireDfc.Enque();
	return KErrNone;
	}

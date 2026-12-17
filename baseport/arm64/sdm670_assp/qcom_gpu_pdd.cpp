// SPDX-License-Identifier: Apache-2.0
// qcom_gpu_pdd.cpp -- the NeoGpu LDD's hardware hooks (neo_gpu_hw.h, GX4) over the Adreno 615's address spaces and CP
// (qcom_adreno.h, GX2 + GX3). A channel's address space is an Adreno TTBR0 table; a job's command buffers go into the
// ring one IB each, and the job retires when its last IB's fence does. SUBMIT answers KErrNotReady until the CP runs
// (the monitor's "gpu cp" today).
#include <kernel/kernel.h>
#include "neo_gpu.h"
#include "qcom_adreno.h"

namespace {

struct SJob { SJob* iNext; TAny* iCookie; TUint32 iFence; TBool iNoIb; };

NFastMutex ListLock;										// Pending: submit (LDD thread) vs retire (NeoGpu DFC)
SJob* Pending;												// in submit order = fence order
SJob** PendingTail = &Pending;

void RetireFn(TAny*)
	{
	for (;;)
		{
		NKern::FMWait(&ListLock);
		SJob* j = Pending;
		if (j && (j->iNoIb || Adreno_Retired(j->iFence)))
			{
			Pending = j->iNext;
			if (!Pending)
				PendingTail = &Pending;
			}
		else
			j = NULL;
		NKern::FMSignal(&ListLock);
		if (!j)
			return;
		// shortcut: every retired job reports KErrNone; per-job faults (KErrAbort) come with GX5's hang/fault handling
		NeoGpu_Retire(j->iCookie, KErrNone);
		NKern::ThreadEnterCS();
		Kern::Free(j);
		NKern::ThreadLeaveCS();
		}
	}

TDfc RetireDfc(RetireFn, NULL, 1);

void AdrenoRetired(TAny*)									// qcom_adreno.cpp's retire DFC (DFC queue 0)
	{
	RetireDfc.Enque();
	}

void Init()
	{
	static TBool done;
	if (done)
		return;
	done = ETrue;
	RetireDfc.SetDfcQ(NeoGpu_DfcQ());
	Adreno_SetRetireHook(AdrenoRetired, NULL);
	}
}

TInt NeoGpuHw_AsCreate(TAny*& aAs)
	{
	Init();
	SAdrenoAs* as = NULL;
	TInt r = Adreno_AddrSpaceCreate(as);
	aAs = as;
	return r;
	}

void NeoGpuHw_AsDestroy(TAny* aAs)
	{
	TInt r = Adreno_AddrSpaceDestroy((SAdrenoAs*)aAs);
	if (r != KErrNone)
		Kern::Printf("[gpu] address space %08x not freed: %d (still running?)", (TUint32)aAs, r);
	}

TInt NeoGpuHw_Map(TAny* aAs, TUint64 aIova, TUint32 aPhys, TUint32 aSize, TUint32 aFlags)
	{
	return Adreno_Map((SAdrenoAs*)aAs, aIova, aPhys, aSize, (aFlags & KNeoGpuBoGpuReadOnly) != 0);
	}

void NeoGpuHw_Unmap(TAny* aAs, TUint64 aIova, TUint32 aSize)
	{
	Adreno_Unmap((SAdrenoAs*)aAs, aIova, aSize);
	}

TInt NeoGpuHw_Submit(const TNeoGpuHwJob& aJob)
	{
	if (!Adreno_Running())
		return KErrNotReady;
	NKern::ThreadEnterCS();
	SJob* j = (SJob*)Kern::AllocZ(sizeof(SJob));
	NKern::ThreadLeaveCS();
	if (!j)
		return KErrNoMemory;
	j->iCookie = aJob.iCookie;
	j->iNoIb = ETrue;
	TInt r = KErrNone;
	for (TInt i = 0; i < aJob.iNrCmds && r == KErrNone; ++i)
		{
		const TNeoGpuHwCmd& c = aJob.iCmds[i];
		if (c.iType == KNeoGpuCmdIbTarget)						// only reached through another IB
			continue;
		if (c.iSize & 3)
			r = KErrArgument;
		else
			r = Adreno_Submit((SAdrenoAs*)aJob.iAs, c.iIova, c.iSize >> 2, j->iFence);
		if (r == KErrNone)
			j->iNoIb = EFalse;
		}
	// shortcut: a ring-full (KErrOverflow) or CPU-switch busy (KErrInUse) answer fails the job, even if its earlier IBs
	// are in the ring; queueing and retrying them waits for GX5
	if (r != KErrNone && j->iNoIb)
		{
		NKern::ThreadEnterCS();
		Kern::Free(j);
		NKern::ThreadLeaveCS();
		return r;
		}
	NKern::FMWait(&ListLock);
	*PendingTail = j;
	PendingTail = &j->iNext;
	NKern::FMSignal(&ListLock);
	if (j->iNoIb)
		RetireDfc.Enque();										// nothing for the GPU: retire it now, in order
	return r;
	}

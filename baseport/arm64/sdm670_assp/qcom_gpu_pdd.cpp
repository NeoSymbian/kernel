// SPDX-License-Identifier: Apache-2.0
// qcom_gpu_pdd.cpp -- the NeoGpu LDD's hardware hooks (neo_gpu_hw.h, GX4) over the Adreno 615's address spaces and CP
// (qcom_adreno.h, GX2 + GX3). A channel's address space is an Adreno TTBR0 table; a job's command buffers go into the
// ring one IB each, and the job retires when its last IB's fence does. SUBMIT answers KErrNotReady until the CP runs
// (GPUINIT's start runs it since the auto-start; the monitor's "gpu cp" for debugging).
// GX5: SUBMIT only queues the job; the NeoGpu DFC (also the Adreno layer's retire and watchdog thread) puts IBs into
// the ring while there is room, so a full ring (or a CPU-switch wait, a recovery, an idle collapse) holds the job
// instead of failing it. After a hang the job holding the hung fence fails with KErrAbort; the later ones in the
// ring never ran and are resubmitted (Linux replays them too). A job running at an SMMU fault fails with KErrAbort.
#include <kernel/kernel.h>
#include "neo_gpu.h"
#include "qcom_adreno.h"

namespace {

// iPushed: commands handled (in the ring, or an IB target); iFirst..iFence: the fences of its IBs in the ring (0: none)
struct SJob { SJob* iNext; TAny* iCookie; SAdrenoAs* iAs; const TNeoGpuHwCmd* iCmds; TInt iNrCmds, iPushed, iErr;
	TUint32 iFirst, iFence; };

NFastMutex ListLock;										// Incoming: submit (LDD thread) vs the NeoGpu DFC
SJob* Incoming;
SJob** InTail = &Incoming;
SJob* Jobs;													// the DFC's own, in submit order = fence order
SJob** Tail = &Jobs;
TUint32 SeenHangs, SeenFaults;

TBool In(TUint32 aFence, const SJob* aJ)					// aFence one of aJ's IBs' fences (wrap-safe)
	{
	return aJ->iFence && (TInt)(aFence - aJ->iFirst) >= 0 && (TInt)(aJ->iFence - aFence) >= 0;
	}

void Faults()												// a recovered hang or an SMMU fault since the last look
	{
	TUint32 hangs, hung, faults, at;
	Adreno_Faults(hangs, hung, faults, at);
	if (faults != SeenFaults)
		{
		SeenFaults = faults;
		// shortcut: one fault marks one job, the last one's; a job that retired before this DFC ran keeps KErrNone
		for (SJob* j = Jobs; j; j = j->iNext)
			if (In(at, j))
				{
				j->iErr = KErrAbort;
				break;
				}
		}
	if (hangs == SeenHangs)
		return;
	SeenHangs = hangs;
	for (SJob* j = Jobs; j; j = j->iNext)
		{
		if (!j->iFence || (TInt)(j->iFence - hung) < 0)
			continue;										// nothing in the ring, or all of it ran before the hang
		if ((TInt)(hung - j->iFirst) >= 0)
			{
			j->iErr = KErrAbort;							// the guilty one (or one partly run): its fences now count
			j->iPushed = j->iNrCmds;						// as retired
			}
		else
			j->iPushed = j->iFirst = j->iFence = 0;			// never ran: again
		}
	}

void Pump()													// IBs into the ring, in job order, while it takes them
	{
	SJob* j = Jobs;
	while (j && j->iPushed == j->iNrCmds)
		j = j->iNext;
	if (!j)
		return;
	TInt r = Adreno_Wake();
	if (r != KErrNone && Adreno_Running())
		return;												// a recovery runs: its hook comes back here
	for (; j; j = j->iNext)
		for (; j->iPushed < j->iNrCmds; ++j->iPushed)
			{
			const TNeoGpuHwCmd& c = j->iCmds[j->iPushed];
			if (c.iType == KNeoGpuCmdIbTarget)				// only reached through another IB
				continue;
			TUint32 f = 0;
			if (r == KErrNone)
				r = Adreno_Submit(j->iAs, c.iIova, c.iSize >> 2, f);
			if (r == KErrOverflow || r == KErrInUse || (r == KErrNotReady && Adreno_Running()))
				return;										// after the next retire (or the recovery)
			if (r != KErrNone)
				{
				j->iErr = j->iErr ? j->iErr : r;			// the GPU is gone (or the IB was refused): its fences
				j->iPushed = j->iNrCmds;					// in the ring still retire first
				r = Adreno_Running() ? KErrNone : r;
				break;
				}
			j->iFirst = j->iFirst ? j->iFirst : f;
			j->iFence = f;
			}
	}

void Retire()												// the done jobs at the head, in order
	{
	for (SJob* j; (j = Jobs) != NULL && j->iPushed == j->iNrCmds && (!j->iFence || Adreno_Retired(j->iFence)); )
		{
		Jobs = j->iNext;
		if (!Jobs)
			Tail = &Jobs;
		NeoGpu_Retire(j->iCookie, j->iErr);
		NKern::ThreadEnterCS();
		Kern::Free(j);
		NKern::ThreadLeaveCS();
		}
	}

void RetireFn(TAny*)
	{
	NKern::FMWait(&ListLock);
	if (Incoming)
		{
		*Tail = Incoming;
		Tail = InTail;
		Incoming = NULL;
		InTail = &Incoming;
		}
	NKern::FMSignal(&ListLock);
	Faults();
	Retire();
	Pump();
	Retire();												// the jobs Pump failed
	}

TDfc RetireDfc(RetireFn, NULL, 1);

void AdrenoRetired(TAny*)									// qcom_adreno.cpp's DFC or watchdog (NeoGpu_DfcQ)
	{
	RetireDfc.Enque();
	}

void Init()
	{
	static TBool done;
	if (done)
		return;
	done = ETrue;
	TUint32 fence;
	Adreno_Faults(SeenHangs, fence, SeenFaults, fence);		// the monitor's tests before the first job don't count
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
	for (TInt i = 0; i < aJob.iNrCmds; ++i)
		{
		const TNeoGpuHwCmd& c = aJob.iCmds[i];
		if (c.iType != KNeoGpuCmdIbTarget && (!c.iSize || (c.iSize & 3) || c.iSize > 0xfffff * 4))
			return KErrArgument;
		}
	NKern::ThreadEnterCS();
	SJob* j = (SJob*)Kern::AllocZ(sizeof(SJob));
	NKern::ThreadLeaveCS();
	if (!j)
		return KErrNoMemory;
	j->iCookie = aJob.iCookie;
	j->iAs = (SAdrenoAs*)aJob.iAs;
	j->iCmds = aJob.iCmds;
	j->iNrCmds = aJob.iNrCmds;
	NKern::FMWait(&ListLock);
	*InTail = j;
	InTail = &j->iNext;
	NKern::FMSignal(&ListLock);
	RetireDfc.Enque();
	return KErrNone;
	}

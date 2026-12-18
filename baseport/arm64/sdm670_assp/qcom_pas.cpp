// SPDX-License-Identifier: Apache-2.0
//
// qcom_pas.cpp -- TrustZone's peripheral authentication service (PAS): the firmware's metadata to TZ (init_image),
// the carve-out declared (mem_setup, for relocatable images), the segments copied in, then auth_and_reset. Used for
// IPA's GSI firmware (telephony C5b, PAS 15, one image in memory), the ADSP (C6, PAS 1, 17 MB streamed segment
// by segment from HWHUB: Pas_Begin, Pas_Segment..., Pas_End), Venus (PAS 9) and the GPU's zap (PAS 13).
// Written from the sequence in Linux drivers/soc/qcom/mdt_loader.c (__qcom_mdt_load) and qcom_scm.c (the PIL calls:
// SCM service 2, init_image 1, mem_setup 2, auth_and_reset 5, is_supported 7).
#include <kernel/kern_priv.h>
#include <platform.h>
#include "board.h"
#include "qcom_scm.h"
#include "qcom_pas.h"

enum { ESvcPil = 2, EInitImage = 1, EMemSetup = 2, EAuthReset = 5, EIsSupported = 7 };
const TUint32 KArgVal = 0, KArgRw = 2;						// Linux QCOM_SCM_VAL, QCOM_SCM_RW
static TUint32 Args(TUint32 aCount, TUint32 aT0 = 0, TUint32 aT1 = 0) { return aCount | aT0 << 4 | aT1 << 6; }

struct SPhdr { TUint32 iType, iOffset, iVaddr, iPaddr, iFilesz, iMemsz, iFlags, iAlign; };
const TUint32 KTypeMask = 7u << 24, KTypeHash = 2u << 24, KRelocatable = 1u << 27;
static TBool Loadable(const SPhdr& aP) { return aP.iType == 1 && (aP.iFlags & KTypeMask) != KTypeHash && aP.iMemsz; }

static TUint8* Map(TUint32 aPhys, TUint32 aSize, DPlatChunkHw*& aChunk)
	{
	aChunk = NULL;
	NKern::ThreadEnterCS();
	TInt r = DPlatChunkHw::New(aChunk, aPhys, (aSize + 0xfff) & ~0xfffu, EMapAttrSupRw | EMapAttrBufferedNC);
	NKern::ThreadLeaveCS();
	return r == KErrNone ? (TUint8*)aChunk->LinearAddress() : NULL;
	}

static void Unmap(DPlatChunkHw* aChunk)
	{
	__e32_memory_barrier();
	NKern::ThreadEnterCS();
	if (aChunk)
		aChunk->Close(NULL);
	NKern::ThreadLeaveCS();
	}

static TInt Pil(TUint aCmd, TUint32 aArgInfo, const TUint64* aArgs, TInt aCount, const char* aWhat)
	{
	TUint64 res[3] = { 0, 0, 0 };
	TInt r = Scm_Call(ESvcPil, aCmd, aArgInfo, aArgs, aCount, res);
	if (r == KErrNone && res[0])
		r = KErrGeneral;									// the call ran; TZ refused
	if (r != KErrNone)
		Kern::Printf("[pas] %s failed: %d (x0 %d, x1 %d)", aWhat, r, r == KErrGeneral && !res[0] ? (TInt)Scm_LastError : 0,
			(TInt)res[0]);
	return r;
	}

// one load per peripheral, several peripherals at once (as Linux, which loads its remoteprocs in parallel): the GPU's
// zap must not wait for the ADSP's 17 MB stream from HWHUB (GX11 start: ~10 s lost at boot). TZ's calls themselves
// are one at a time (Scm_Call's lock). A slot is claimed and found under SlotLock; only its owner fills and frees it.
struct SLoad
	{
	TBool iUsed;
	TUint32 iPas, iBase, iPhys, iSize, iPhnum;
	SPhdr iPh[32];
	};
static SLoad Slots[4];
static NFastMutex SlotLock;

static SLoad* Find(TUint32 aPas, TBool aUsed = ETrue)	// aUsed false: a free slot
	{
	for (TUint i = 0; i < sizeof(Slots) / sizeof(Slots[0]); ++i)
		if (aUsed ? Slots[i].iUsed && Slots[i].iPas == aPas : !Slots[i].iUsed)
			return &Slots[i];
	return NULL;
	}

static TInt Busy()										// loads in flight
	{
	TInt n = 0;
	for (TUint i = 0; i < sizeof(Slots) / sizeof(Slots[0]); ++i)
		n += Slots[i].iUsed;
	return n;
	}

static void Done(SLoad* aL)
	{
	NKern::FMWait(&SlotLock);
	aL->iUsed = EFalse;
	NKern::FMSignal(&SlotLock);
	}

static TInt Begin(SLoad& L, TUint32 aPas, const TUint8* aMdt, TUint32 aMdtLen, TUint32 aPhys, TUint32 aSize)
	{
	if (aMdtLen < 0x34 || memcompare(aMdt, 4, (const TUint8*)"\x7f" "ELF", 4) != 0)
		return KErrCorrupt;
	TUint32 phoff = *(const TUint32*)(aMdt + 28), phnum = *(const TUint16*)(aMdt + 44);
	if (phoff + phnum * sizeof(SPhdr) > aMdtLen || phnum > sizeof(L.iPh) / sizeof(L.iPh[0]))
		return KErrCorrupt;
	memcpy(L.iPh, aMdt + phoff, phnum * sizeof(SPhdr));
	const SPhdr* ph = L.iPh;
	TUint64 args[3] = { aPas, 0, 0 };
	TUint64 res[3] = { 0, 0, 0 };
	// is_supported: logged only. Linux's IPA path never asks, and this TZ answers it with an odd error (0xffcfffc0)
	TInt sup = Scm_Call(ESvcPil, EIsSupported, Args(1), args, 1, res);
	Kern::Printf("[pas] %d: is_supported -> %d (%d)", aPas, sup, (TInt)res[0]);
	TUint32 minAddr = 0xffffffff, maxAddr = 0;
	TBool reloc = EFalse;
	for (TUint32 i = 0; i < phnum; ++i)
		if (Loadable(ph[i]))
			{
			minAddr = Min(minAddr, ph[i].iPaddr);
			maxAddr = Max(maxAddr, (ph[i].iPaddr + ph[i].iMemsz + 0xfff) & ~0xfffu);	// 4 KB up, as mdt_loader
			reloc |= (ph[i].iFlags & KRelocatable) != 0;
			}
	if (minAddr > maxAddr || maxAddr - minAddr > aSize)
		return KErrTooBig;

	// 1. the metadata, in physically contiguous memory TZ reads (the .mdt exactly: headers + hash segment)
	TPhysAddr md;
	TUint32 mdSize = (aMdtLen + 0xfff) & ~0xfffu;
	NKern::ThreadEnterCS();
	TInt r = Epoc::AllocPhysicalRam(mdSize, md);
	NKern::ThreadLeaveCS();
	if (r != KErrNone)
		return r;
	DPlatChunkHw* c;
	TUint8* p = Map(md, mdSize, c);
	if (p)
		{
		memcpy(p, aMdt, aMdtLen);
		Unmap(c);
		args[1] = md;
		Kern::Printf("[pas] %d: init_image, metadata %d bytes at %08x", aPas, aMdtLen, (TUint32)md);
		r = Pil(EInitImage, Args(2, KArgVal, KArgRw), args, 2, "init_image");
		}
	else
		r = KErrNoMemory;
	NKern::ThreadEnterCS();
	Epoc::FreePhysicalRam(md, mdSize);
	NKern::ThreadLeaveCS();
	if (r != KErrNone)
		return r;

	// 2. a relocatable image: tell TZ where it goes
	if (reloc)
		{
		args[1] = aPhys;
		args[2] = maxAddr - minAddr;
		Kern::Printf("[pas] %d: mem_setup %08x + %x", aPas, aPhys, maxAddr - minAddr);
		if ((r = Pil(EMemSetup, Args(3), args, 3, "mem_setup")) != KErrNone)
			return r;
		}
	L.iBase = reloc ? minAddr : aPhys;
	L.iPhys = aPhys;
	L.iSize = aSize;
	L.iPhnum = phnum;
	return KErrNone;
	}

const TInt KBusyPolls = 100;								// 10 s: the same peripheral's load, or TZ refusing during another

TInt Pas_Begin(TUint32 aPas, const TUint8* aMdt, TUint32 aMdtLen, TUint32 aPhys, TUint32 aSize)
	{
	for (TInt i = 0; ; ++i)
		{
		NKern::FMWait(&SlotLock);
		SLoad* l = Find(aPas) ? NULL : Find(0, EFalse);	// the same peripheral twice (or all slots taken) waits
		if (l)
			{
			l->iUsed = ETrue;
			l->iPas = aPas;
			}
		TInt others = Busy() - (l != NULL);
		NKern::FMSignal(&SlotLock);
		TInt r = KErrInUse;
		if (l)
			{
			if ((r = Begin(*l, aPas, aMdt, aMdtLen, aPhys, aSize)) == KErrNone)
				return KErrNone;
			Done(l);
			if (!others)
				return r;									// alone and refused: a real error
			if (!i)
				Kern::Printf("[pas] %d: refused while %d other loads run: again until they end", aPas, others);
			}
		if (i == KBusyPolls)
			return KErrInUse;
		NKern::Sleep(NKern::TimerTicks(100));
		}
	}

// a window over [aPhys, aPhys + aLen) in the carve-out, mapped for this one copy
static TInt Copy(TUint32 aPhys, const TUint8* aData, TUint32 aLen)
	{
	TUint32 page = aPhys & ~0xfffu;
	DPlatChunkHw* c;
	TUint8* p = Map(page, aPhys - page + aLen, c);
	if (!p)
		return KErrNoMemory;
	if (aData)
		memcpy(p + (aPhys - page), aData, aLen);
	else
		memclr(p + (aPhys - page), aLen);
	Unmap(c);
	return KErrNone;
	}

TInt Pas_Segment(TUint32 aPas, TUint32 aIndex, TUint32 aOffset, const TUint8* aData, TUint32 aLen)
	{
	SLoad* l = Find(aPas);								// only this load's owner frees its slot
	if (!l || aIndex >= l->iPhnum || !Loadable(l->iPh[aIndex]))
		return KErrArgument;
	const SPhdr& h = l->iPh[aIndex];
	TUint32 off = h.iPaddr - l->iBase;
	if (h.iPaddr < l->iBase || off + h.iMemsz > l->iSize || h.iFilesz > h.iMemsz || aOffset > h.iFilesz
		|| aLen > h.iFilesz - aOffset)
		return KErrCorrupt;
	return Copy(l->iPhys + off + aOffset, aData, aLen);
	}

TInt Pas_End(TUint32 aPas)
	{
	SLoad* l = Find(aPas);
	if (!l)
		return KErrNotReady;
	TInt r = KErrNone;
	for (TUint32 i = 0; i < l->iPhnum && r == KErrNone; ++i)	// each segment's tail past its file data is zeros
		{
		const SPhdr& h = l->iPh[i];
		if (Loadable(h) && h.iMemsz > h.iFilesz)
			for (TUint32 at = h.iFilesz; at < h.iMemsz && r == KErrNone; at += 0x100000)
				r = Copy(l->iPhys + h.iPaddr - l->iBase + at, NULL, Min(h.iMemsz - at, 0x100000u));
		}
	TUint64 args[1] = { aPas };
	if (r == KErrNone)
		{
		// TZ checks the segments against the hash and starts the peripheral
		Kern::Printf("[pas] %d: segments copied; auth_and_reset", aPas);
		r = Pil(EAuthReset, Args(1), args, 1, "auth_and_reset");
		Kern::Printf("[pas] %d: in %08x -> %d", aPas, l->iPhys, r);
		}
	Done(l);
	return r;
	}

void Pas_Abort(TUint32 aPas)
	{
	if (SLoad* l = Find(aPas))
		Done(l);
	}

TInt Pas_Load(TUint32 aPas, const TUint8* aImage, TUint32 aLen, TUint32 aMdtLen, TUint32 aPhys, TUint32 aSize)
	{
	if (aMdtLen > aLen)
		return KErrCorrupt;
	TInt r = Pas_Begin(aPas, aImage, aMdtLen, aPhys, aSize);
	if (r != KErrNone)
		return r;											// never abort a load Pas_Begin didn't give us
	const SLoad* l = Find(aPas);
	for (TUint32 i = 0; r == KErrNone && i < l->iPhnum; ++i)
		{
		const SPhdr& h = l->iPh[i];
		if (!Loadable(h))
			continue;
		r = h.iOffset + h.iFilesz > aLen ? KErrCorrupt : Pas_Segment(aPas, i, 0, aImage + h.iOffset, h.iFilesz);
		}
	if (r == KErrNone)
		return Pas_End(aPas);
	Pas_Abort(aPas);
	return r;
	}

// Linux qcom_scm_pas_shutdown: PIL service 2, command 6, one value argument (peripheral ID).
TInt Pas_Shutdown(TUint32 aPas)
	{
	Pas_Abort(aPas);									// a load half-way is dropped
	TUint64 args[1] = { aPas };
	return Pil(6, Args(1), args, 1, "shutdown");
	}

// SPDX-License-Identifier: Apache-2.0
//
// d_display.cpp -- the NeoDisplay LDD (docs hardware/display.md DP2, uAPI neo_display.h), generic: one channel at a
// time for the screen's owner, installed at boot like the GPU LDD (d_gpu.cpp). The board's display sits behind
// neo_display_hw.h (bonito: qcom_dpu.cpp, QEMU virt: a64_ramfb.cpp); the weak defaults here say there is none.
// Frame boundaries come from the board (NeoDisplay_Frame, interrupt context); a DFC on DfcQue1 completes the waiters.
#include <kernel/kern_priv.h>
#include <kernel/cache.h>
#include "neo_display.h"
#include "neo_display_hw.h"
#include "a64_dbgmon.h"

__attribute__((weak)) TInt NeoDisplayHw_Info(TNeoDisplayHwInfo&) { return KErrNotSupported; }
__attribute__((weak)) TInt NeoDisplayHw_Vsync(TBool) { return KErrNotSupported; }
__attribute__((weak)) void NeoDisplayHw_Present(TPhysAddr, TLinAddr, TUint32, const TNeoDisplayRect&) {}
__attribute__((weak)) TInt NeoDisplayHw_Restore() { return KErrNone; }
__attribute__((weak)) TInt NeoDisplayHw_Commit(const TNeoDisplayHwPlane*, TInt) { return KErrNotSupported; }
__attribute__((weak)) TInt NeoDisplayHw_Signature(TUint32*) { return KErrNotSupported; }
__attribute__((weak)) TInt NeoDisplayHw_Option(TInt, TInt) { return KErrNotSupported; }
__attribute__((weak)) TInt NeoDisplayHw_Planes(const TNeoDisplayHwPlane*, TInt) { return KErrNotSupported; }

// iHeight: lines (DP5; the screen's for a DP4 buffer); iFormat: XRGB or NV12 (its Cb Cr lines follow the Y lines);
// iWc: write-combined, never cleaned
struct SBuf { DChunk* iChunk; TLinAddr iKern; TPhysAddr iPhys; TUint32 iStride; TBool iImported; TUint32 iHeight;
	TUint32 iFormat; TBool iWc; };
struct SWaiter { TClientDataRequest<TNeoDisplayFrame>* iReq; DThread* iThread; TUint64 iFrame; TUint32 iSerial;
	TBool iArmed; };

static TNeoDisplayHwInfo Hw;
static DMutex* TheLock;										// thread-context state: TheOwner, Bufs, Present
static const TAny* TheOwner;									// the open channel or the monitor's test; NULL: boot framebuffer
static SBuf Bufs[KNeoDisplayMaxBuffers];
static TSpinLock FrameLock(TSpinLock::EOrderGenericIrqHigh0);	// below: shared with NeoDisplay_Frame
static TUint64 Frames, FrameTs;
static TUint32 Serial, Pending, Shown;						// last handed out, in flight (0: none), on screen (0: none)
static TUint32 PendingBufs, ShownBufs;						// the buffers in flight and on screen, a bit per id
static TBool Stacked;											// the last Present or Commit was a plane stack (DP4)
static TUint32 ShownFrame;										// Frames when Shown was reported (dp4-miss)
// dp4-miss, KNeoDisplayCapQueue: one Commit behind Pending, armed by the frame boundary that reports Pending shown
// (in its interrupt: the board's NeoDisplayHw_Planes is then interrupt-safe), well before the next latch
static TUint32 Queued, QueuedBufs, QueuedCount, QueueErrors;
static TNeoDisplayHwPlane QueuedHw[KNeoDisplayMaxPlanes];
static SWaiter VsyncW, PresentedW;
// the monitor's "shot": the last stack armed (TheLock): its planes and their buffers' ids; 0 planes: the boot framebuffer
static TNeoDisplayHwPlane ScreenHw[KNeoDisplayMaxPlanes];
static TUint8 ScreenBuf[KNeoDisplayMaxPlanes];
static TInt ScreenCount;

static void Remember(const TNeoDisplayHwPlane* aHw, const TUint8* aBuf, TInt aCount)
	{
	memcpy(ScreenHw, aHw, aCount * sizeof(aHw[0]));
	memcpy(ScreenBuf, aBuf, aCount);
	ScreenCount = aCount;
	}
struct STest { TBool iOn; TInt iN; TUint64 iLast, iMin, iMax, iSum; TInt iOff; };	// vsynctest's intervals
static STest Test;

static void FrameDfcFn(TAny*);
static TDfc FrameDfc(FrameDfcFn, NULL, 1);

static TUint64 Ns(TUint64 aTs)
	{
	TUint64 f = NKern::TimestampFrequency();
	return aTs / f * 1000000000ull + aTs % f * 1000000000ull / f;
	}

void NeoDisplay_Frame(TUint64 aTimestamp, TBool aLatched)
	{
	TInt irq = __SPIN_LOCK_IRQSAVE(FrameLock);
	if (Test.iOn && Test.iLast)								// intervals between frames seen during the test only
		{
		TUint64 d = aTimestamp - Test.iLast;
		Test.iMin = Test.iN ? Min(Test.iMin, d) : d;
		Test.iMax = Max(Test.iMax, d);
		Test.iSum += d;
		TUint64 us = d * 1000000 / NKern::TimestampFrequency();
		Test.iOff += us < 16200 || us > 17200;				// 60 Hz is 16667 us
		++Test.iN;
		}
	if (Test.iOn)
		Test.iLast = aTimestamp;
	++Frames;
	FrameTs = aTimestamp;
	if (aLatched && Pending)
		{
		Shown = Pending, ShownBufs = PendingBufs, ShownFrame = (TUint32)Frames;
		Pending = 0, PendingBufs = 0;
		if (Queued)
			{
			if (NeoDisplayHw_Planes(QueuedHw, QueuedCount) == KErrNone)
				Pending = Queued, PendingBufs = QueuedBufs;
			else
				Shown = Queued, ++QueueErrors;					// never armed: reported so its waiters don't hang
			Queued = 0, QueuedBufs = 0;
			}
		}
	__SPIN_UNLOCK_IRQRESTORE(FrameLock, irq);
	if (NKern::CurrentContext() == NKern::EThread)
		FrameDfc.Enque();
	else
		FrameDfc.Add();
	}

static void Snapshot(TNeoDisplayFrame& aF)					// FrameLock held
	{
	aF.iFrame = Frames;
	aF.iTimeNs = FrameTs;									// raw; Ns() outside the lock
	aF.iSerial = Shown;
	aF.iPad = ShownFrame;
	}

// aThread: the waiter's thread, taken under FrameLock as it was disarmed (once the request completes, its thread can
// arm it again at once)
static void Complete(SWaiter& aW, DThread* aThread, const TNeoDisplayFrame& aF, TInt aReason)
	{
	aW.iReq->Data() = aF;
	aW.iReq->Data().iTimeNs = Ns(aF.iTimeNs);
	Kern::QueueRequestComplete(aThread, aW.iReq, aReason);
	aThread->AsyncClose();
	}

static void FrameDfcFn(TAny*)
	{
	TNeoDisplayFrame f;
	TInt irq = __SPIN_LOCK_IRQSAVE(FrameLock);
	Snapshot(f);
	TBool v = VsyncW.iArmed && Frames >= VsyncW.iFrame;
	TBool p = PresentedW.iArmed && Shown && (TInt)(Shown - PresentedW.iSerial) >= 0;
	DThread* vt = VsyncW.iThread;
	DThread* pt = PresentedW.iThread;
	VsyncW.iArmed = VsyncW.iArmed && !v;
	PresentedW.iArmed = PresentedW.iArmed && !p;
	__SPIN_UNLOCK_IRQRESTORE(FrameLock, irq);
	if (v)
		Complete(VsyncW, vt, f, KErrNone);
	if (p)
		Complete(PresentedW, pt, f, KErrNone);
	}

static void Cancel(SWaiter& aW)								// thread context
	{
	TInt irq = __SPIN_LOCK_IRQSAVE(FrameLock);
	TBool armed = aW.iArmed;
	DThread* t = aW.iThread;
	aW.iArmed = EFalse;
	TNeoDisplayFrame f;
	Snapshot(f);
	__SPIN_UNLOCK_IRQRESTORE(FrameLock, irq);
	if (armed)
		Complete(aW, t, f, KErrCancel);
	}

static TInt Arm(SWaiter& aW, TRequestStatus* aStatus, TAny* aFrame, TBool aPresented)	// client thread
	{
	TNeoDisplayFrame in;
	kumemget32(&in, aFrame, sizeof(in));
	TInt r = aW.iReq->SetStatus(aStatus);
	if (r != KErrNone)
		return r;												// still busy: KErrInUse
	aW.iReq->SetDestPtr(aFrame);
	DThread* t = &Kern::CurrentThread();
	NKern::ThreadEnterCS();
	t->Open();
	NKern::ThreadLeaveCS();
	TInt irq = __SPIN_LOCK_IRQSAVE(FrameLock);
	TBool busy = aW.iArmed;
	if (!busy)
		{
		aW.iThread = t;
		aW.iFrame = Frames + 1;
		aW.iSerial = in.iSerial;
		aW.iArmed = ETrue;
		}
	__SPIN_UNLOCK_IRQRESTORE(FrameLock, irq);
	if (busy)
		{
		NKern::ThreadEnterCS();
		t->Close(NULL);
		NKern::ThreadLeaveCS();
		aW.iReq->Reset();
		return KErrInUse;
		}
	if (aPresented)
		FrameDfc.Enque();										// already on screen: complete at once
	return KErrNone;
	}

// ---- buffers and presents (TheLock held, in a critical section)

static TInt FreeSlot()
	{
	for (TInt i = 0; i < KNeoDisplayMaxBuffers; ++i)
		if (!Bufs[i].iChunk)
			return i;
	return KErrOverflow;
	}

// a contiguous cached shared chunk; aThread: open a handle in its process (NULL: kernel only, the monitor's test)
// DP5: a buffer's format, lines and the bytes the display reads; KErrNotSupported / KErrArgument for ones it can't
const TUint64 KMaxBufferBytes = 64 << 20;						// 2.5 screens of 4K XRGB; a 1080p NV12 set is 9 MB
static TInt Shape(TNeoDisplayBuffer& aB, TUint32& aBytes)
	{
	TUint32 f = aB.iFormat ? aB.iFormat : KNeoDisplayFormatXrgb8888;
	if (f != KNeoDisplayFormatXrgb8888 && !(f == KNeoDisplayFormatNv12 && (Hw.iCaps & KNeoDisplayCapVideo)))
		return KErrNotSupported;
	if (!aB.iHeight)											// DP4: screen-sized, lines at least as wide as the screen
		{
		if (f != KNeoDisplayFormatXrgb8888 || (aB.iStride && aB.iStride < Hw.iWidth * 4))
			return KErrArgument;
		aB.iHeight = Hw.iHeight;
		}
	TUint32 align = f == KNeoDisplayFormatNv12 ? 64 : 4;
	if (aB.iStride < 4 || (aB.iStride & (align - 1)) || aB.iStride > 0xffff || aB.iHeight > 0x4000 ||
		(f == KNeoDisplayFormatNv12 && (aB.iHeight & 1)))
		return KErrArgument;
	TUint64 bytes = (TUint64)aB.iStride * aB.iHeight * (f == KNeoDisplayFormatNv12 ? 3 : 2) / 2;
	if (bytes > KMaxBufferBytes)
		return KErrArgument;
	aB.iFormat = f;
	aBytes = (TUint32)bytes;
	return KErrNone;
	}

static TInt AllocLocked(DThread* aThread, TNeoDisplayBuffer& aB)
	{
	if (!aB.iStride)
		aB.iStride = Hw.iWidth * 4;							// GX8: else a longer line (the GPU's 2D engine: 64 bytes)
	TBool wc = aB.iFlags & KNeoDisplayBufferWc;
	TUint32 bytes = 0;
	TInt r = (aB.iFlags & ~KNeoDisplayBufferWc) ? KErrArgument : Shape(aB, bytes);
	if (r != KErrNone)
		return r;
	TUint32 stride = aB.iStride;
	TInt id = FreeSlot();
	if (id < 0)
		return id;
	TUint32 size = Kern::RoundToPageSize(bytes);
	TChunkCreateInfo info;
	info.iType = TChunkCreateInfo::ESharedKernelMultiple;
	info.iMaxSize = size;
	info.iMapAttr = wc ? EMapAttrBufferedNC : EMapAttrCachedMax;	// DP5: write-combined, as GPU buffers (d_gpu.cpp)
	info.iOwnsMemory = ETrue;
	DChunk* chunk = NULL;
	TLinAddr kern = 0;
	TUint32 attr = 0, phys = 0;
	r = Kern::ChunkCreate(info, chunk, kern, attr);
	if (r == KErrNone)
		r = Kern::ChunkCommitContiguous(chunk, 0, size, phys);
	if (r == KErrNone)
		{
		memclr((TAny*)kern, size);								// never show another process's old pages
		Cache::SyncMemoryBeforeDmaWrite(kern, size);
		}
	TInt h = r == KErrNone && aThread ? Kern::MakeHandleAndOpen(aThread, chunk, EOwnerProcess) : r;
	if (h < 0)
		{
		if (chunk)
			Kern::ChunkClose(chunk);
		return h;
		}
	Bufs[id].iChunk = chunk, Bufs[id].iKern = kern, Bufs[id].iPhys = phys, Bufs[id].iStride = stride;
	Bufs[id].iImported = EFalse, Bufs[id].iHeight = aB.iHeight, Bufs[id].iFormat = aB.iFormat, Bufs[id].iWc = wc;
	aB.iId = id, aB.iChunk = h, aB.iOffset = 0, aB.iStride = stride, aB.iSize = bytes;
	aB.iFlags = wc ? KNeoDisplayBufferWc : 0;
	return KErrNone;
	}

static TInt ImportLocked(TNeoDisplayBuffer& aB)
	{
	TUint32 size = 0;
	TInt r = Shape(aB, size);
	if (r != KErrNone)
		return r;
	if (aB.iOffset & 3)
		return KErrArgument;
	TInt id = FreeSlot();
	if (id < 0)
		return id;
	DChunk* chunk = Kern::OpenSharedChunk(&Kern::CurrentThread(), aB.iChunk, EFalse);
	if (!chunk)
		return KErrBadHandle;
	TLinAddr kern = 0;
	TUint32 attr = 0, phys = 0;
	r = Kern::ChunkPhysicalAddress(chunk, aB.iOffset, size, kern, attr, phys);
	if (r != KErrNone)											// 1: not contiguous; or not committed / too small
		{
		Kern::ChunkClose(chunk);
		return r > 0 ? KErrNotSupported : r;
		}
	Bufs[id].iChunk = chunk, Bufs[id].iKern = kern, Bufs[id].iPhys = phys, Bufs[id].iStride = aB.iStride;
	// shortcut: an imported buffer is always cleaned (its mapping's attributes aren't checked)
	Bufs[id].iImported = ETrue, Bufs[id].iHeight = aB.iHeight, Bufs[id].iFormat = aB.iFormat, Bufs[id].iWc = EFalse;
	aB.iId = id, aB.iSize = size, aB.iFlags = 0;
	return KErrNone;
	}

static TInt FreeLocked(TUint32 aId)
	{
	if (aId >= (TUint32)KNeoDisplayMaxBuffers || !Bufs[aId].iChunk)
		return KErrArgument;
	TInt irq = __SPIN_LOCK_IRQSAVE(FrameLock);
	TBool busy = ((ShownBufs | PendingBufs | QueuedBufs) >> aId) & 1;
	__SPIN_UNLOCK_IRQRESTORE(FrameLock, irq);
	if (busy)
		return KErrInUse;
	Kern::ChunkClose(Bufs[aId].iChunk);						// the caller's handle keeps its own reference
	memclr(&Bufs[aId], sizeof(SBuf));
	return KErrNone;
	}

static void Clean(const SBuf& aB, const TNeoDisplayRect& aD)	// a rectangle inside the buffer
	{
	if (aB.iWc)
		return;
	if (aB.iFormat == KNeoDisplayFormatNv12)					// DP5: whole lines of Y, then of Cb Cr
		{
		TInt y0 = aD.iY & ~1, y1 = aD.iY + aD.iHeight;
		Cache::SyncMemoryBeforeDmaWrite(aB.iKern + y0 * aB.iStride, (y1 - y0) * aB.iStride);
		Cache::SyncMemoryBeforeDmaWrite(aB.iKern + (aB.iHeight + y0 / 2) * aB.iStride, ((y1 + 1) / 2 - y0 / 2) * aB.iStride);
		return;
		}
	// whole lines: one range (GX8: with a padded line, the padding is cleaned too)
	if (aD.iWidth * 4 == (TInt)aB.iStride || (aD.iX == 0 && (TUint32)aD.iWidth == Hw.iWidth))
		Cache::SyncMemoryBeforeDmaWrite(aB.iKern + aD.iY * aB.iStride, aD.iHeight * aB.iStride);
	else
		for (TInt y = aD.iY; y < aD.iY + aD.iHeight; ++y)
			Cache::SyncMemoryBeforeDmaWrite(aB.iKern + y * aB.iStride + aD.iX * 4, aD.iWidth * 4);
	}

// the flip is armed before Pending is set: an interrupt in between can only report it one frame late
static void Armed(TUint32 aBufs, TUint32& aSerial)
	{
	TInt irq = __SPIN_LOCK_IRQSAVE(FrameLock);
	Serial = Serial + 1 ? Serial + 1 : 1;
	Pending = Serial, PendingBufs = aBufs;
	aSerial = Serial;
	__SPIN_UNLOCK_IRQRESTORE(FrameLock, irq);
	}

static TInt PresentLocked(TUint32 aId, TNeoDisplayRect aD, TUint32& aSerial)
	{
	if (aId >= (TUint32)KNeoDisplayMaxBuffers || !Bufs[aId].iChunk || Bufs[aId].iFormat != KNeoDisplayFormatXrgb8888 ||
		Bufs[aId].iHeight != Hw.iHeight || Bufs[aId].iStride < Hw.iWidth * 4)
		return KErrArgument;
	TInt irq = __SPIN_LOCK_IRQSAVE(FrameLock);
	TBool busy = Pending != 0;
	__SPIN_UNLOCK_IRQRESTORE(FrameLock, irq);
	if (busy)
		return KErrNotReady;
	const SBuf& b = Bufs[aId];
	TInt w = Hw.iWidth, h = Hw.iHeight;
	if (aD.iWidth <= 0 || aD.iHeight <= 0)
		aD.iX = 0, aD.iY = 0, aD.iWidth = w, aD.iHeight = h;
	TInt x0 = Max(aD.iX, 0), y0 = Max(aD.iY, 0);
	TInt x1 = (TInt)Min((TInt64)aD.iX + aD.iWidth, (TInt64)w), y1 = (TInt)Min((TInt64)aD.iY + aD.iHeight, (TInt64)h);
	if (x0 >= x1 || y0 >= y1)
		x0 = y0 = x1 = y1 = 0;									// all outside: a flip with nothing to clean
	aD.iX = x0, aD.iY = y0, aD.iWidth = x1 - x0, aD.iHeight = y1 - y0;
	Clean(b, aD);
	if (Stacked)												// a plane stack on screen: this buffer alone again
		{
		TNeoDisplayHwPlane p = { b.iPhys, b.iKern, b.iStride, KNeoDisplayFormatXrgb8888, { 0, 0, w, h }, 0, 0, 255, 0 };
		TInt r = NeoDisplayHw_Planes(&p, 1);
		if (r != KErrNone)
			return r;
		Stacked = EFalse;
		}
	else
		NeoDisplayHw_Present(b.iPhys, b.iKern, b.iStride, aD);
	TNeoDisplayHwPlane shown = { b.iPhys, b.iKern, b.iStride, KNeoDisplayFormatXrgb8888, { 0, 0, w, h }, 0, 0, 255, 0 };
	TUint8 id = (TUint8)aId;
	Remember(&shown, &id, 1);
	Armed(1u << aId, aSerial);
	return KErrNone;
	}

// DP4: a plane stack, bottom first (neo_display.h ENeoDisplayCommit)
static TInt CommitLocked(TNeoDisplayCommit& aC)
	{
	if (!(Hw.iCaps & KNeoDisplayCapPlanes))
		return KErrNotSupported;
	if (aC.iCount < 1 || aC.iCount > (TUint32)KNeoDisplayMaxPlanes)
		return KErrArgument;
	TNeoDisplayHwPlane hw[KNeoDisplayMaxPlanes];
	TUint8 ids[KNeoDisplayMaxPlanes];
	memclr(hw, sizeof(hw));
	TUint32 bufs = 0;
	TInt w = Hw.iWidth, h = Hw.iHeight, videos = 0;
	TBool video = Hw.iCaps & KNeoDisplayCapVideo;
	for (TUint32 i = 0; i < aC.iCount; ++i)
		{
		const TNeoDisplayPlane& p = aC.iPlanes[i];
		const TNeoDisplayRect& s = p.iSrc;
		if (p.iBuffer >= (TUint32)KNeoDisplayMaxBuffers || !Bufs[p.iBuffer].iChunk)
			return KErrArgument;
		const SBuf& b = Bufs[p.iBuffer];
		TBool nv12 = p.iFormat == KNeoDisplayFormatNv12;
		TInt dw = p.iDstWidth ? p.iDstWidth : s.iWidth, dh = p.iDstHeight ? p.iDstHeight : s.iHeight;
		TBool vid = nv12 || dw != s.iWidth || dh != s.iHeight;	// DP5: a video plane (VIG1 on bonito)
		videos += vid;
		TInt bw = nv12 ? b.iStride : b.iStride / 4;				// the buffer's pixels per line
		if (p.iAlpha > 255 || (nv12 ? b.iFormat != KNeoDisplayFormatNv12 : b.iFormat != KNeoDisplayFormatXrgb8888 ||
				(p.iFormat != KNeoDisplayFormatXrgb8888 && p.iFormat != KNeoDisplayFormatArgb8888)) ||
			(p.iFlags & ~(KNeoDisplayPlanePremultiplied | KNeoDisplayPlaneBt709)) ||
			!NeoDisplay_Fits(s.iX, s.iWidth, bw) || !NeoDisplay_Fits(s.iY, s.iHeight, b.iHeight) ||
			!NeoDisplay_Fits(p.iX, dw, w) || !NeoDisplay_Fits(p.iY, dh, h) ||
			(vid && (!video || !i || videos > 1 || p.iFormat == KNeoDisplayFormatArgb8888)) ||	// VIG1: opaque
			(nv12 && ((s.iX | s.iY | s.iWidth | s.iHeight) & 1)) ||
			(!i && (s.iX || s.iY || s.iWidth != w || s.iHeight != h || p.iX || p.iY)))
			return KErrArgument;
		hw[i].iPhys = b.iPhys, hw[i].iKern = b.iKern, hw[i].iStride = b.iStride, hw[i].iFormat = p.iFormat;
		hw[i].iSrc = s, hw[i].iX = p.iX, hw[i].iY = p.iY, hw[i].iAlpha = p.iAlpha;
		hw[i].iFlags = p.iFlags & (KNeoDisplayPlanePremultiplied | KNeoDisplayPlaneBt709);
		hw[i].iPhysUv = nv12 ? b.iPhys + b.iStride * b.iHeight : 0;
		hw[i].iDstWidth = dw, hw[i].iDstHeight = dh;
		bufs |= 1u << p.iBuffer;
		ids[i] = (TUint8)p.iBuffer;
		}
	if (NeoDisplayHw_Check(hw, aC.iCount) != KErrNone)			// the board's limits (scaling, line length) too
		return KErrArgument;
	// DP4 (dp4-miss): cleaned before the busy check, so a caller can clean while the last commit is still in flight
	// (KErrNotReady: cleaned, not committed) and commit with no clean right after it lands, inside the short gap
	// between the frame report and the next latch
	for (TUint32 i = 0; i < aC.iCount; ++i)
		{
		const TNeoDisplayRect& c = aC.iPlanes[i].iClean;
		const SBuf& b = Bufs[aC.iPlanes[i].iBuffer];
		TInt bw = b.iFormat == KNeoDisplayFormatNv12 ? b.iStride : b.iStride / 4;
		TInt x0 = Max(c.iX, 0), y0 = Max(c.iY, 0);
		TInt x1 = (TInt)Min((TInt64)c.iX + c.iWidth, (TInt64)bw), y1 = (TInt)Min((TInt64)c.iY + c.iHeight, (TInt64)b.iHeight);
		if (c.iWidth > 0 && c.iHeight > 0 && x0 < x1 && y0 < y1)
			{
			TNeoDisplayRect r = { x0, y0, x1 - x0, y1 - y0 };
			Clean(Bufs[aC.iPlanes[i].iBuffer], r);
			}
		}
	TInt irq = __SPIN_LOCK_IRQSAVE(FrameLock);
	TBool busy = Pending != 0;
	TBool queue = busy && !Queued && (Hw.iCaps & KNeoDisplayCapQueue);
	if (queue)
		{
		memcpy(QueuedHw, hw, aC.iCount * sizeof(hw[0]));
		QueuedCount = aC.iCount, QueuedBufs = bufs;
		Serial = Serial + 1 ? Serial + 1 : 1;
		Queued = aC.iSerial = Serial;
		}
	__SPIN_UNLOCK_IRQRESTORE(FrameLock, irq);
	if (queue)
		{
		Stacked = ETrue;
		Remember(hw, ids, aC.iCount);
		return KErrNone;
		}
	if (busy)
		return KErrNotReady;
	TInt r = NeoDisplayHw_Planes(hw, aC.iCount);
	if (r != KErrNone)
		return r;
	Stacked = ETrue;
	Remember(hw, ids, aC.iCount);
	Armed(bufs, aC.iSerial);
	return KErrNone;
	}

static TInt OpenLocked(const TAny* aOwner)
	{
	if (TheOwner)
		return KErrInUse;
	TInt r = NeoDisplayHw_Info(Hw);
	if (r == KErrNone)
		r = NeoDisplayHw_Vsync(ETrue);
	if (r == KErrNone)
		TheOwner = aOwner;
	return r;
	}

// the owner is gone: the boot framebuffer back, then the buffers freed (only once the display stopped reading them)
static void CloseLocked()
	{
	TInt irq = __SPIN_LOCK_IRQSAVE(FrameLock);
	Queued = 0, QueuedBufs = 0;										// not armed by a frame boundary from here on
	__SPIN_UNLOCK_IRQRESTORE(FrameLock, irq);
	TInt r = NeoDisplayHw_Restore();
	NeoDisplayHw_Vsync(EFalse);
	irq = __SPIN_LOCK_IRQSAVE(FrameLock);
	Serial = Pending = Shown = 0, PendingBufs = ShownBufs = 0;		// the next owner's serials start at 1
	Stacked = EFalse;
	__SPIN_UNLOCK_IRQRESTORE(FrameLock, irq);
	ScreenCount = 0;
	for (TInt i = 0; i < KNeoDisplayMaxBuffers; ++i)
		if (Bufs[i].iChunk)
			{
			if (r == KErrNone)
				Kern::ChunkClose(Bufs[i].iChunk);
			memclr(&Bufs[i], sizeof(SBuf));
			}
	if (r != KErrNone)
		Kern::Printf("[display] the boot framebuffer didn't come back (%d): buffers kept", r);
	TheOwner = NULL;
	}

static void Enter() { NKern::ThreadEnterCS(); Kern::MutexWait(*TheLock); }
static void Leave() { Kern::MutexSignal(*TheLock); NKern::ThreadLeaveCS(); }

// ---- the channel

class DNeoDisplayChannel : public DLogicalChannelBase
	{
public:
	virtual ~DNeoDisplayChannel();
	virtual TInt DoCreate(TInt aUnit, const TDesC8* aInfo, const TVersion& aVer);
	virtual TInt Request(TInt aReqNo, TAny* a1, TAny* a2);
private:
	TInt Control(TInt aFunction, TAny* a1, TAny* a2);
	TBool iOwner;
	};

TInt DNeoDisplayChannel::DoCreate(TInt, const TDesC8*, const TVersion& aVer)
	{
	if (!Kern::CurrentThreadHasCapability(ECapabilityMultimediaDD, __PLATSEC_DIAGNOSTIC_STRING("NeoDisplay")))
		return KErrPermissionDenied;
	if (!Kern::QueryVersionSupported(TVersion(KNeoDisplayVersion, 0, 0), aVer))
		return KErrNotSupported;
	Enter();
	TInt r = TheOwner ? KErrInUse : KErrNone;
	if (r == KErrNone && !VsyncW.iReq)							// kept for the boot: one channel at a time
		r = Kern::CreateClientDataRequest(VsyncW.iReq);
	if (r == KErrNone && !PresentedW.iReq)
		r = Kern::CreateClientDataRequest(PresentedW.iReq);
	if (r == KErrNone)
		r = OpenLocked(this);
	iOwner = r == KErrNone;
	Leave();
	return r;
	}

DNeoDisplayChannel::~DNeoDisplayChannel()						// also on process death
	{
	if (!iOwner)
		return;
	Cancel(VsyncW);
	Cancel(PresentedW);
	Kern::MutexWait(*TheLock);										// destructors run in a critical section
	CloseLocked();
	Kern::MutexSignal(*TheLock);
	}

TInt DNeoDisplayChannel::Request(TInt aReqNo, TAny* a1, TAny* a2)
	{
	if (aReqNo == KMaxTInt)										// DoCancel(mask)
		{
		if ((TUint)a1 & KNeoDisplayCancelVsync)
			Cancel(VsyncW);
		if ((TUint)a1 & KNeoDisplayCancelPresented)
			Cancel(PresentedW);
		return KErrNone;
		}
	if (aReqNo < 0)												// DoRequest: a1 = the status, a2 = the args {a1, a2}
		{
		TRequestStatus* st = (TRequestStatus*)a1;
		TAny* args[2];
		kumemget32(args, a2, sizeof(args));
		TInt fn = ~aReqNo;
		TInt r = fn == ENeoDisplayNotifyVsync ? Arm(VsyncW, st, args[0], EFalse)
			: fn == ENeoDisplayNotifyPresented ? Arm(PresentedW, st, args[0], ETrue) : KErrNotSupported;
		if (r != KErrNone)
			Kern::RequestComplete(st, r);
		return r;
		}
	return Control(aReqNo, a1, a2);
	}

TInt DNeoDisplayChannel::Control(TInt aFunction, TAny* a1, TAny* a2)
	{
	switch (aFunction)
		{
	case ENeoDisplayGetInfo:
		{
		TNeoDisplayInfo i = { Hw.iWidth, Hw.iHeight, Hw.iWidth * 4, KNeoDisplayFormatXrgb8888, Hw.iRefreshMilliHz,
			Hw.iCaps & KNeoDisplayCapPlanes ? (TUint32)KNeoDisplayMaxPlanes : 1, Hw.iCaps | KNeoDisplayCapImport |
			(Hw.iCaps & KNeoDisplayCapPlanes ? KNeoDisplayCapCleanFirst : 0),
			KNeoDisplayMaxBuffers };
		kumemput32(a1, &i, sizeof(i));
		return KErrNone;
		}
	case ENeoDisplayGetFrame:
		{
		TNeoDisplayFrame f;
		TInt irq = __SPIN_LOCK_IRQSAVE(FrameLock);
		Snapshot(f);
		__SPIN_UNLOCK_IRQRESTORE(FrameLock, irq);
		f.iTimeNs = Ns(f.iTimeNs);
		kumemput32(a1, &f, sizeof(f));
		return KErrNone;
		}
	case ENeoDisplayBufferAlloc:
	case ENeoDisplayBufferImport:
		{
		TNeoDisplayBuffer b;
		kumemget32(&b, a1, sizeof(b));
		Enter();
		TInt r = aFunction == ENeoDisplayBufferAlloc ? AllocLocked(&Kern::CurrentThread(), b) : ImportLocked(b);
		Leave();
		if (r == KErrNone)
			kumemput32(a1, &b, sizeof(b));						// a bad pointer here panics the caller, which owns the handle
		return r;
		}
	case ENeoDisplayBufferFree:
		{
		Enter();
		TInt r = FreeLocked((TUint32)a1);
		Leave();
		return r;
		}
	case ENeoDisplayPresent:
		{
		TNeoDisplayPresent p;
		kumemget32(&p, a1, sizeof(p));
		Enter();
		TInt r = PresentLocked(p.iBuffer, p.iDamage, p.iSerial);
		Leave();
		if (r == KErrNone)
			kumemput32(a1, &p, sizeof(p));
		return r;
		}
	case ENeoDisplayCommit:
		{
		// DP5: a2 = the caller's sizeof(TNeoDisplayPlane); 0 = DP4's, without iDstWidth/iDstHeight (left 0)
		const TInt KDp4Plane = _FOFF(TNeoDisplayPlane, iDstWidth);
		TInt ps = a2 ? (TInt)a2 : KDp4Plane;
		if (ps != KDp4Plane && ps != (TInt)sizeof(TNeoDisplayPlane))
			return KErrArgument;
		TNeoDisplayCommit c;
		memclr(&c, sizeof(c));
		kumemget32(&c, a1, _FOFF(TNeoDisplayCommit, iPlanes));
		for (TInt i = 0; i < KNeoDisplayMaxPlanes && i < (TInt)c.iCount; ++i)
			kumemget32(&c.iPlanes[i], (const TUint8*)a1 + _FOFF(TNeoDisplayCommit, iPlanes) + i * ps, ps);
		Enter();
		TInt r = CommitLocked(c);
		Leave();
		if (r == KErrNone)
			kumemput32((TUint8*)a1 + _FOFF(TNeoDisplayCommit, iSerial), &c.iSerial, sizeof(c.iSerial));
		return r;
		}
	default:
		return KErrNotSupported;
		}
	}

class DNeoDisplayDevice : public DLogicalDevice
	{
public:
	DNeoDisplayDevice() { iVersion = TVersion(KNeoDisplayVersion, 0, 0); }
	virtual TInt Install() { return SetName(&KNeoDisplayName); }
	virtual void GetCaps(TDes8& aDes) const { Kern::InfoCopy(aDes, (const TUint8*)&iVersion, sizeof(iVersion)); }
	virtual TInt Create(DLogicalChannelBase*& aChannel)
		{
		aChannel = new DNeoDisplayChannel;
		return aChannel ? KErrNone : KErrNoMemory;
		}
	};

void A64StartNeoDisplay()
	{
	FrameDfc.SetDfcQ(Kern::DfcQue1());						// 48: above the UI threads, so vsync isn't late
	NKern::ThreadEnterCS();
	_LIT(KLockName, "NeoDisplay");
	TInt r = Kern::MutexCreate(TheLock, KLockName, KMutexOrdGeneral3);
	DLogicalDevice* ld = r == KErrNone ? new DNeoDisplayDevice : NULL;
	r = ld ? Kern::InstallLogicalDevice(ld) : r == KErrNone ? KErrNoMemory : r;
	if (ld && r != KErrNone)
		ld->Close(NULL);
	NKern::ThreadLeaveCS();
	TNeoDisplayHwInfo hw;
	TInt h = NeoDisplayHw_Info(hw);
	Kern::Printf("[display] NeoDisplay LDD -> %d (hardware %d: %dx%d, caps %x)", r, h, h ? 0 : hw.iWidth,
		h ? 0 : hw.iHeight, h ? 0 : hw.iCaps);
	}

// ---- the monitor ("dpu" on bonito and on QEMU virt)

static TBool Eq(const TPtrC8& aWord, const char* aLit)
	{
	TInt n = 0;
	while (aLit[n])
		++n;
	return aWord.Length() == n && memcompare(aWord.Ptr(), n, (const TUint8*)aLit, n) == 0;
	}

static TUint32 Us(TUint64 aTicks) { return (TUint32)(aTicks * 1000000 / NKern::TimestampFrequency()); }

static void Status()
	{
	TInt irq = __SPIN_LOCK_IRQSAVE(FrameLock);
	TUint64 frames = Frames, ts = FrameTs;
	TUint32 serial = Serial, pending = Pending, shown = Shown, queued = Queued, errors = QueueErrors;
	TInt pb = PendingBufs, sb = ShownBufs, qb = QueuedBufs;
	TBool v = VsyncW.iArmed, p = PresentedW.iArmed;
	__SPIN_UNLOCK_IRQRESTORE(FrameLock, irq);
	A64Mon_Say("display: channel %s; frames %d (last at %d ms); serial %d, pending %d (bufs %x), shown %d (bufs %x),"
		" queued %d (bufs %x, %d failed); waiting vsync %d presented %d",
		!TheOwner ? "closed" : TheOwner == (const TAny*)&Test ? "the monitor's test" : "open",
		(TInt)frames, (TInt)(Ns(ts) / 1000000), serial, pending, pb, shown, sb, queued, qb, errors, v, p);
	for (TInt i = 0; i < KNeoDisplayMaxBuffers; ++i)
		if (Bufs[i].iChunk)
			A64Mon_Say("display buf %d: phys %08x stride %d%s", i, Bufs[i].iPhys, Bufs[i].iStride,
				Bufs[i].iImported ? " (imported)" : "");
	}

// 120 frame boundaries with timestamps (expect 16667 us each at 60 Hz)
static void VsyncTest()
	{
	Enter();
	TBool mine = !TheOwner;
	TInt r = mine ? NeoDisplayHw_Info(Hw) : KErrNone;
	if (r == KErrNone && mine)
		r = NeoDisplayHw_Vsync(ETrue);
	Leave();
	if (r != KErrNone)
		{
		A64Mon_Say("dpu vsynctest: no vsync (%d)", r);
		return;
		}
	TInt irq = __SPIN_LOCK_IRQSAVE(FrameLock);
	memclr(&Test, sizeof(Test));
	Test.iOn = ETrue;
	TUint64 f0 = Frames;
	__SPIN_UNLOCK_IRQRESTORE(FrameLock, irq);
	TUint32 t0 = NKern::TickCount();
	while (Test.iN < 120 && NKern::TickCount() - t0 < (TUint32)NKern::TimerTicks(3000))
		NKern::Sleep(NKern::TimerTicks(20));
	irq = __SPIN_LOCK_IRQSAVE(FrameLock);
	STest t = Test;
	Test.iOn = EFalse;
	TUint64 frames = Frames - f0;
	__SPIN_UNLOCK_IRQRESTORE(FrameLock, irq);
	if (mine)
		{
		Enter();
		NeoDisplayHw_Vsync(EFalse);
		Leave();
		}
	A64Mon_Say("dpu vsynctest: %d intervals (%d frames) in %d ms; us min %d avg %d max %d; outside 16.2-17.2 ms %d",
		t.iN, (TInt)frames, (NKern::TickCount() - t0) * NKern::TickPeriod() / 1000, t.iN ? Us(t.iMin) : 0,
		t.iN ? Us(t.iSum / t.iN) : 0, Us(t.iMax), t.iOff);
	}

// the LDD's own path from the kernel: two buffers, a white bar moving down 16 lines a frame over a dark screen, each
// frame drawn into the free buffer once the last Present is on screen, then Present(damage = the old and new bar)
static void PresentTest(TInt aCount)
	{
	Enter();
	TInt r = OpenLocked(&Test);
	TNeoDisplayBuffer b[2];
	for (TInt i = 0; r == KErrNone && i < 2; ++i)
		{
		memclr(&b[i], sizeof(b[i]));
		r = AllocLocked(NULL, b[i]);
		}
	Leave();
	if (r != KErrNone)
		{
		A64Mon_Say("dpu presenttest: open/alloc -> %d (a channel open: -14)", r);
		if (r != KErrInUse)
			{
			Enter();
			if (TheOwner == &Test)
				CloseLocked();
			Leave();
			}
		return;
		}
	const TInt KBar = 32, KStep = 16, w = Hw.iWidth, h = Hw.iHeight;
	for (TInt i = 0; i < 2; ++i)
		{
		TUint32* p = (TUint32*)Bufs[b[i].iId].iKern;
		for (TInt k = 0; k < b[i].iStride / 4 * h; ++k)
			p[k] = 0xff202020;
		}
	TInt done = 0, late = 0, bar[2] = { -1, -1 };
	TUint32 minUs = KMaxTUint32, maxUs = 0, sumUs = 0, serial = 0;
	TUint64 f0 = Frames, ts0 = NKern::Timestamp();
	for (; done < aCount && r == KErrNone; ++done)
		{
		TInt k = done & 1, y = done * KStep % (h - KBar);
		TUint32* p = (TUint32*)Bufs[b[k].iId].iKern;
		TInt stride = b[k].iStride / 4, lo = y, hi = y + KBar;
		if (bar[k] >= 0)
			{
			for (TInt yy = bar[k]; yy < bar[k] + KBar; ++yy)
				for (TInt x = 0; x < w; ++x)
					p[yy * stride + x] = 0xff202020;
			lo = Min(lo, bar[k]), hi = Max(hi, bar[k] + KBar);
			}
		for (TInt yy = y; yy < y + KBar; ++yy)
			for (TInt x = 0; x < w; ++x)
				p[yy * stride + x] = 0xffffffff;
		bar[k] = y;
		TNeoDisplayRect d = { 0, lo, w, hi - lo };
		TUint64 t = NKern::Timestamp();
		Enter();
		r = PresentLocked(b[k].iId, d, serial);
		Leave();
		TUint32 t0 = NKern::TickCount();					// on screen within 100 ms, or fail
		while (r == KErrNone && (TInt)(Shown - serial) < 0)
			if (NKern::TickCount() - t0 > (TUint32)NKern::TimerTicks(100))
				r = KErrTimedOut;
			else
				NKern::Sleep(1);
		if (r != KErrNone)
			break;
		TUint32 us = Us(FrameTs - t);
		minUs = Min(minUs, us), maxUs = Max(maxUs, us), sumUs += us;
		late += us > 17200;
		}
	TUint32 ms = Us(NKern::Timestamp() - ts0) / 1000;
	TInt frames = (TInt)(Frames - f0);
	Enter();
	CloseLocked();
	Leave();
	A64Mon_Say("dpu presenttest: %d/%d presented (%d) in %d ms, %d frames; present -> on screen us min %d avg %d max %d;"
		" over 17.2 ms %d; boot framebuffer back", done, aCount, r, ms, frames, done ? minUs : 0, done ? sumUs / done : 0,
		maxUs, late);
	}

// ---- DP3: the CPU composer (QEMU virt's planes, and planetest's reference)

static TUint32 Mix(TUint32 aS, TUint32 aD, TUint32 aA, TInt aRound)	// one 8-bit channel, aS over aD with alpha aA
	{
	TUint32 a = aA + (aA >> 7);								// 0..256 for the shift variants
	switch (aRound)
		{
	case 1:
		return (aS * aA + aD * (255 - aA)) / 255;
	case 2:
		return (aS * a + aD * (256 - a)) >> 8;
	case 3:
		return (aS * a + aD * (256 - a) + 128) >> 8;
	default:
		return (aS * aA + aD * (255 - aA) + 127) / 255;
		}
	}

// DRM's blend modes: opaque formats blend with the plane alpha, ARGB by coverage (alpha = pixel alpha x plane alpha)
// or premultiplied (colour x plane alpha + below x (1 - pixel alpha x plane alpha))
static TUint32 Over(TUint32 aS, TUint32 aD, const TNeoDisplayHwPlane& aP, TInt aRound)
	{
	TBool argb = aP.iFormat == KNeoDisplayFormatArgb8888;
	TUint32 pa = argb ? aS >> 24 : 255, A = aP.iAlpha;
	TUint32 fa = A == 255 ? pa : Mix(pa, 0, A, aRound);	// the pixel's effective alpha
	TUint32 out = 0xff000000;
	if (argb && (aP.iFlags & KNeoDisplayPlanePremultiplied))
		{
		for (TInt sh = 0; sh < 24; sh += 8)
			{
			TUint32 c = Mix((aS >> sh) & 0xff, 0, A, aRound) + Mix((aD >> sh) & 0xff, 0, 255 - fa, aRound);
			out |= (c > 255 ? 255 : c) << sh;
			}
		return out;
		}
	if (fa == 255)
		return aS | 0xff000000;
	if (fa == 0)
		return aD | 0xff000000;
	for (TInt sh = 0; sh < 24; sh += 8)
		out |= Mix((aS >> sh) & 0xff, (aD >> sh) & 0xff, fa, aRound) << sh;
	return out;
	}

void NeoDisplay_Compose(TUint32* aDst, TUint32 aStride, TInt aWidth, TInt aHeight, const TNeoDisplayHwPlane* aPlanes,
	TInt aCount, TInt aRound)
	{
	TUint32 words = aStride / 4;
	for (TInt y = 0; y < aHeight; ++y)
		for (TInt x = 0; x < aWidth; ++x)
			aDst[y * words + x] = 0xff000000;
	for (TInt i = 0; i < aCount; ++i)
		{
		const TNeoDisplayHwPlane& p = aPlanes[i];
		TInt x0 = Max(p.iX, 0), y0 = Max(p.iY, 0);
		TInt x1 = Min(p.iX + p.iSrc.iWidth, aWidth), y1 = Min(p.iY + p.iSrc.iHeight, aHeight);
		for (TInt y = y0; y < y1; ++y)
			{
			const TUint32* s = (const TUint32*)(p.iKern + (p.iSrc.iY + y - p.iY) * p.iStride) + (p.iSrc.iX - p.iX);
			TUint32* d = aDst + y * words;
			for (TInt x = x0; x < x1; ++x)
				d[x] = Over(s[x], d[x], p, aRound);
			}
		}
	}

// ---- the monitor's "shot": the screen as the display shows it, from the last stack armed, composed by the CPU a line
// at a time (nearest-pixel scaling, NV12 converted), under TheLock so no buffer goes while it is read

static TUint32 Yuv(TInt aY, TInt aU, TInt aV, TBool a709)		// limited range, as Files' yuv.rs
	{
	TInt c = 298 * (aY - 16) + 128, d = aU - 128, e = aV - 128;
	TInt rgb[3] = { (c + (a709 ? 459 : 409) * e) >> 8, (c - (a709 ? 55 : 100) * d - (a709 ? 136 : 208) * e) >> 8,
		(c + (a709 ? 541 : 516) * d) >> 8 };
	TUint32 out = 0xff000000;
	for (TInt k = 0; k < 3; ++k)
		out |= (TUint32)(rgb[k] < 0 ? 0 : rgb[k] > 255 ? 255 : rgb[k]) << (16 - 8 * k);
	return out;
	}

TInt NeoDisplay_Shot(TNeoDisplayShotLine aLine, TAny* aArg)
	{
	if (!TheLock)
		return KErrNotFound;
	NKern::ThreadEnterCS();
	Kern::MutexWait(*TheLock);
	TInt w = Hw.iWidth, h = Hw.iHeight, n = ScreenCount;
	for (TInt i = 0; i < n; ++i)
		if (!Bufs[ScreenBuf[i]].iChunk || Bufs[ScreenBuf[i]].iKern != ScreenHw[i].iKern)
			n = 0;												// a buffer gone since (no channel now)
	TUint32* row = n ? (TUint32*)Kern::Alloc(w * 4) : NULL;
	TInt r = !n ? KErrNotFound : row ? KErrNone : KErrNoMemory;
	for (TInt y = 0; r == KErrNone && y < h; ++y)
		{
		for (TInt x = 0; x < w; ++x)
			row[x] = 0xff000000;
		for (TInt i = 0; i < n; ++i)
			{
			const TNeoDisplayHwPlane& p = ScreenHw[i];
			TInt dw = p.iDstWidth ? p.iDstWidth : p.iSrc.iWidth, dh = p.iDstHeight ? p.iDstHeight : p.iSrc.iHeight;
			if (y < p.iY || y >= p.iY + dh)
				continue;
			TBool nv12 = p.iFormat == KNeoDisplayFormatNv12;
			TInt sy = p.iSrc.iY + (TInt)((TInt64)(y - p.iY) * p.iSrc.iHeight / dh);
			const TUint8* line = (const TUint8*)p.iKern + sy * p.iStride;
			const TUint8* uv = nv12 ? (const TUint8*)p.iKern + (p.iPhysUv - p.iPhys) + (sy / 2) * p.iStride : NULL;
			for (TInt x = Max(p.iX, 0), x1 = Min(p.iX + dw, w); x < x1; ++x)
				{
				TInt sx = p.iSrc.iX + (TInt)((TInt64)(x - p.iX) * p.iSrc.iWidth / dw);
				TUint32 s = nv12 ? Yuv(line[sx], uv[sx & ~1], uv[sx | 1], p.iFlags & KNeoDisplayPlaneBt709) :
					((const TUint32*)line)[sx];
				row[x] = Over(s, row[x], p, 0);
				}
			}
		aLine(row, y, w, h, aArg);
		}
	Kern::Free(row);
	Kern::MutexSignal(*TheLock);
	NKern::ThreadLeaveCS();
	return r;
	}

// ---- DP3's planetest: a 4-plane commit against the CPU's picture of it, shown as one plane

struct STestBuf { TPhysAddr iPhys; DPlatChunkHw* iChunk; TUint32* iLin; TUint32 iSize; };

static TInt NewTestBuf(STestBuf& aB, TUint32 aBytes)		// contiguous, cached, kernel only; in a critical section
	{
	aB.iSize = Kern::RoundToPageSize(aBytes);
	TInt r = Epoc::AllocPhysicalRam(aB.iSize, aB.iPhys, 12);
	if (r == KErrNone && (r = DPlatChunkHw::New(aB.iChunk, aB.iPhys, aB.iSize, EMapAttrSupRw | EMapAttrCachedMax)) != KErrNone)
		Epoc::FreePhysicalRam(aB.iPhys, aB.iSize);
	aB.iLin = r == KErrNone ? (TUint32*)aB.iChunk->LinearAddress() : NULL;
	return r;
	}

static void FreeTestBuf(STestBuf& aB)
	{
	if (!aB.iLin)
		return;
	aB.iChunk->Close(NULL);
	Epoc::FreePhysicalRam(aB.iPhys, aB.iSize);
	aB.iLin = NULL;
	}

// a pattern that changes with every pixel's position, so a wrong crop or position changes the picture; ARGB: a
// 16-pixel checker of alpha 255 and 0 (exact under any rounding)
static void Pattern(STestBuf& aB, TInt aW, TInt aH, TInt aId, TBool aArgb)
	{
	for (TInt y = 0; y < aH; ++y)
		for (TInt x = 0; x < aW; ++x)
			{
			TUint32 r = (x * (aId + 1) + aId * 40) & 0xff, g = (y * 3 + aId * 70) & 0xff, b = ((x ^ y) + aId * 90) & 0xff;
			TUint32 a = !aArgb || ((x >> 4) + (y >> 4)) & 1 ? 0xff : 0;
			if ((x & 31) == 0 || (y & 31) == 0)				// a grid line
				r = g = b = 0xff - aId * 40;
			aB.iLin[y * aW + x] = a << 24 | r << 16 | g << 8 | b;
			}
	Cache::SyncMemoryBeforeDmaWrite((TLinAddr)aB.iLin, aW * aH * 4);	// the display doesn't snoop
	}

static void SetPlane(TNeoDisplayHwPlane& aP, const STestBuf& aB, TInt aBufW, TBool aArgb, TInt aSx, TInt aSy, TInt aW,
	TInt aH, TInt aX, TInt aY, TUint32 aAlpha)
	{
	aP.iPhys = aB.iPhys, aP.iKern = (TLinAddr)aB.iLin, aP.iStride = aBufW * 4;
	aP.iFormat = aArgb ? KNeoDisplayFormatArgb8888 : KNeoDisplayFormatXrgb8888;
	aP.iSrc.iX = aSx, aP.iSrc.iY = aSy, aP.iSrc.iWidth = aW, aP.iSrc.iHeight = aH;
	aP.iX = aX, aP.iY = aY, aP.iAlpha = aAlpha, aP.iFlags = 0;
	aP.iPhysUv = 0, aP.iDstWidth = 0, aP.iDstHeight = 0;			// 1:1, RGB
	}

// commit, then read the screen's signature: aSig[0] the picture, aSig[1] the same once more (stable: equal)
static TInt Shot(const TNeoDisplayHwPlane* aPlanes, TInt aCount, TUint32* aSig, TInt aHoldS)
	{
	aSig[0] = aSig[1] = aSig[2] = 0;
	TInt r = NeoDisplayHw_Commit(aPlanes, aCount);
	if (r == KErrNone && aHoldS)
		NKern::Sleep(NKern::TimerTicks(aHoldS * 1000));
	return r == KErrNone ? NeoDisplayHw_Signature(aSig) : r;
	}

static TBool Same(const TUint32* aA, const TUint32* aB) { return aA[0] == aA[1] && aB[0] == aB[1] && aA[0] == aB[0]; }

// the scene, bottom to top: a full-screen background; a cropped opaque card; an ARGB checker with holes (coverage); a
// cropped card on top. Planes 1-3 overlap; every crop starts inside its buffer
struct SScene
	{
	TInt iW, iH, iBw[3], iBh[3];
	STestBuf iBg, iRef, iB[3];
	TNeoDisplayHwPlane iPl[KNeoDisplayHwMaxPlanes], iOne;		// iOne: iRef as one full-screen plane
	TUint32 iMs;												// the patterns + the first reference
	};

static TInt SceneOpen(SScene& aS)
	{
	memclr(&aS, sizeof(aS));
	Enter();
	TInt r = TheOwner ? KErrInUse : NeoDisplayHw_Info(Hw);
	if (r == KErrNone)
		TheOwner = &Test;
	Leave();
	if (r != KErrNone)
		return r;
	const TInt W = Hw.iWidth, H = Hw.iHeight;
	aS.iW = W, aS.iH = H;
	aS.iBw[0] = W / 2, aS.iBw[1] = W / 2, aS.iBw[2] = W / 3, aS.iBh[0] = H / 4, aS.iBh[1] = H / 4, aS.iBh[2] = H / 6;
	NKern::ThreadEnterCS();
	r = NewTestBuf(aS.iBg, W * H * 4);
	if (r == KErrNone)
		r = NewTestBuf(aS.iRef, W * H * 4);
	for (TInt i = 0; r == KErrNone && i < 3; ++i)
		r = NewTestBuf(aS.iB[i], aS.iBw[i] * aS.iBh[i] * 4);
	NKern::ThreadLeaveCS();
	if (r != KErrNone)
		return r;
	TUint32 t0 = NKern::TickCount();
	Pattern(aS.iBg, W, H, 0, EFalse);
	for (TInt i = 0; i < 3; ++i)
		Pattern(aS.iB[i], aS.iBw[i], aS.iBh[i], i + 1, i == 1);
	SetPlane(aS.iPl[0], aS.iBg, W, EFalse, 0, 0, W, H, 0, 0, 255);
	SetPlane(aS.iPl[1], aS.iB[0], aS.iBw[0], EFalse, W / 16, H / 32, W / 3, H / 6, W / 10, H / 8, 255);
	SetPlane(aS.iPl[2], aS.iB[1], aS.iBw[1], ETrue, W / 40, H / 80, W / 2 - W / 20, H / 4 - H / 40, W / 4, H / 5, 255);
	SetPlane(aS.iPl[3], aS.iB[2], aS.iBw[2], EFalse, W / 24, H / 48, W / 4, H / 8, W / 2, H / 4 + H / 16, 255);
	SetPlane(aS.iOne, aS.iRef, W, EFalse, 0, 0, W, H, 0, 0, 255);
	aS.iMs = (NKern::TickCount() - t0) * NKern::TickPeriod() / 1000;
	return KErrNone;
	}

// the boot framebuffer back, the options reset, the buffers freed (only once the display stopped reading them)
static TInt SceneClose(SScene& aS, TBool aCommitted)
	{
	NeoDisplayHw_Option(KNeoDisplayOptPipes, 0);
	NeoDisplayHw_Option(KNeoDisplayOptLmOp, -1);
	NeoDisplayHw_Option(KNeoDisplayOptVigCsc, 0);
	TInt rr = aCommitted ? NeoDisplayHw_Commit(NULL, 0) : KErrNone;
	NKern::ThreadEnterCS();
	if (rr == KErrNone)
		{
		FreeTestBuf(aS.iBg), FreeTestBuf(aS.iRef);
		for (TInt i = 0; i < 3; ++i)
			FreeTestBuf(aS.iB[i]);
		}
	NKern::ThreadLeaveCS();
	Enter();
	TheOwner = NULL;
	Leave();
	return rr;
	}

static void Reference(SScene& aS, const TNeoDisplayHwPlane* aPlanes, TInt aCount, TInt aRound)
	{
	NeoDisplay_Compose(aS.iRef.iLin, aS.iW * 4, aS.iW, aS.iH, aPlanes, aCount, aRound);
	Cache::SyncMemoryBeforeDmaWrite((TLinAddr)aS.iRef.iLin, aS.iW * aS.iH * 4);
	}

static void PlaneTest(TInt aHoldS)
	{
	SScene s;
	TInt r = SceneOpen(s), rr = KErrNone, match = -1;
	if (r != KErrNone)
		{
		A64Mon_Say("dpu planetest: %d (-14: a channel is open)", r);
		if (r != KErrInUse)
			SceneClose(s, EFalse);
		return;
		}
	TUint32 sig4[3] = { 0, 0, 0 }, sigRef[3] = { 0, 0, 0 }, sigCtl[3] = { 0, 0, 0 }, sigBlend[3] = { 0, 0, 0 };
	TUint32 sigV[4][3] = { { 0 } }, sigDma[3] = { 0, 0, 0 };
	TBool exact = EFalse, control = EFalse, viaDma = EFalse;
	TNeoDisplayHwPlane* pl = s.iPl;
	TNeoDisplayHwPlane onDma[2] = { pl[0], s.iOne };				// the reference again, full screen on DMA2
	// the exact tier: alpha only 0 or 255, so the picture can't depend on how the display rounds
	Reference(s, pl, 4, 0);
	if ((r = Shot(pl, 4, sig4, aHoldS)) == KErrNone && (r = Shot(&s.iOne, 1, sigRef, aHoldS)) == KErrNone &&
		(r = Shot(onDma, 2, sigDma, aHoldS)) == KErrNone)
		{
		exact = Same(sig4, sigRef), viaDma = Same(sig4, sigDma);
		pl[1].iSrc.iX += 1;										// the control: a crop one pixel off must show
		r = Shot(pl, 4, sigCtl, 0);
		pl[1].iSrc.iX -= 1;
		control = r == KErrNone && sigCtl[0] != sigRef[0];
		}
	A64Mon_Say("dpu planetest: %dx%d, buffers + reference in %d ms; 4 planes %08x/%08x, the cpu's as one plane"
		" %08x/%08x: %s; a crop 1 px off %08x: %s (%d)", s.iW, s.iH, s.iMs, sig4[0], sig4[1], sigRef[0], sigRef[1],
		exact ? "MATCH" : "DIFFER", sigCtl[0], control ? "differs" : "SAME (the signature can't see it)", r);
	A64Mon_Say("dpu planetest: the cpu's picture on dma2 (full screen) %08x/%08x h%x: %s", sigDma[0], sigDma[1],
		sigDma[2], viaDma ? "MATCH" : "DIFFER");
	// the blend tier: the top card at plane alpha 0x80; which rounding of the cpu's matches the display's
	pl[3].iAlpha = 0x80;
	if (r == KErrNone)
		r = Shot(pl, 4, sigBlend, 0);
	for (TInt v = 0; r == KErrNone && v < 4; ++v)
		{
		Reference(s, pl, 4, v);
		if ((r = Shot(&s.iOne, 1, sigV[v], 0)) == KErrNone && match < 0 && Same(sigBlend, sigV[v]))
			match = v;
		}
	A64Mon_Say("dpu planetest blend: 4 planes %08x/%08x; cpu rounding 0..3: %08x %08x %08x %08x; matches %d (%d)",
		sigBlend[0], sigBlend[1], sigV[0][0], sigV[1][0], sigV[2][0], sigV[3][0], match, r);
	rr = SceneClose(s, ETrue);
	A64Mon_Say("dpu planetest: %s (exact tier %s, control %s; %d); health %x/%x; boot framebuffer back: %d",
		r == KErrNone && exact && control ? "PASS" : "FAIL", exact ? "matches" : "differs",
		control ? "ok" : "bad", r, sig4[2], sigRef[2], rr);
	}

// one diagnosis step: the planes vs the cpu's picture of them as one plane. Returns 1 match, 0 differ, < 0 an error
static TInt Step(SScene& aS, const char* aName, const TNeoDisplayHwPlane* aPlanes, TInt aCount, TInt aHoldS)
	{
	TUint32 a[3] = { 0, 0, 0 }, b[3] = { 0, 0, 0 };
	Reference(aS, aPlanes, aCount, 0);
	TInt r = Shot(aPlanes, aCount, a, aHoldS);
	if (r == KErrNone)
		r = Shot(&aS.iOne, 1, b, 0);
	TInt same = Same(a, b);
	A64Mon_Say("dpu step %s: planes %08x/%08x h%x, cpu %08x/%08x h%x: %s (%d)", aName, a[0], a[1], a[2], b[0], b[1],
		b[2], r != KErrNone ? "ERROR" : same ? "MATCH" : "DIFFER", r);
	return r != KErrNone ? r : same;
	}

// localise a planetest mismatch in one run: planes added one at a time; one opaque card on each pipe; the card as
// ARGB (alpha bytes all 0xff), cropped, at an odd position; the 4 planes with the pipes in z order, with LM_OP_MODE's
// low bits 0 (no alpha out), with the checker as XRGB (no pixel alpha). h<n> = health (bit 0 underrun, 1/2 VBIF)
static void PlaneSteps(TInt aHoldS)
	{
	SScene s;
	TInt r = SceneOpen(s);
	if (r != KErrNone)
		{
		A64Mon_Say("dpu planetest steps: %d (-14: a channel is open)", r);
		if (r != KErrInUse)
			SceneClose(s, EFalse);
		return;
		}
	A64Mon_Say("dpu planetest steps: %dx%d; board word (bonito: LM_0 op mode) %08x", s.iW, s.iH,
		NeoDisplayHw_Option(KNeoDisplayOptInfo, 0));
	const TNeoDisplayHwPlane* pl = s.iPl;
	TNeoDisplayHwPlane p[KNeoDisplayHwMaxPlanes];
	TInt done = 0, ok = 0, k;
	#define STEP(name, planes, n) if (r >= 0) { k = Step(s, name, planes, n, aHoldS); ++done; ok += k > 0; r = k < 0 ? k : r; }
	STEP("1 vig0 background", pl, 1);
	STEP("2 + card on dma2", pl, 2);
	STEP("3 + argb checker on dma1", pl, 3);
	STEP("4 + card on dma0 (= planetest)", pl, 4);
	p[0] = pl[0];
	SetPlane(p[1], s.iB[0], s.iBw[0], EFalse, 0, 0, s.iW / 3, s.iH / 6, 100, 100, 255);	// a card, no crop
	STEP("card alone on dma2", p, 2);
	NeoDisplayHw_Option(KNeoDisplayOptPipes, 0x3120);			// plane 1 on DMA1
	STEP("card alone on dma1", p, 2);
	NeoDisplayHw_Option(KNeoDisplayOptPipes, 0x3210);			// plane 1 on DMA0
	STEP("card alone on dma0", p, 2);
	NeoDisplayHw_Option(KNeoDisplayOptPipes, 0);
	p[1].iFormat = KNeoDisplayFormatArgb8888;					// its alpha bytes are 0xff: the same picture
	STEP("card on dma2 as argb", p, 2);
	p[1].iFormat = KNeoDisplayFormatXrgb8888;
	p[1].iSrc.iX = 7, p[1].iSrc.iY = 5;
	STEP("card on dma2 cropped at 7,5", p, 2);
	p[1].iSrc.iX = p[1].iSrc.iY = 0, p[1].iX = 101, p[1].iY = 103;
	STEP("card on dma2 at 101,103", p, 2);
	p[1] = pl[2];
	STEP("argb checker alone on dma2", p, 2);
	NeoDisplayHw_Option(KNeoDisplayOptPipes, 0x3210);			// VIG0, DMA0, DMA1, DMA2 bottom to top
	STEP("4 planes, pipes in z order", pl, 4);
	NeoDisplayHw_Option(KNeoDisplayOptPipes, 0);
	NeoDisplayHw_Option(KNeoDisplayOptLmOp, 0);
	STEP("4 planes, lm op low bits 0", pl, 4);
	NeoDisplayHw_Option(KNeoDisplayOptLmOp, -1);
	for (TInt i = 0; i < 4; ++i)
		p[i] = pl[i];
	p[2].iFormat = KNeoDisplayFormatXrgb8888;
	STEP("4 planes, checker as xrgb", p, 4);
	#undef STEP
	TInt rr = SceneClose(s, ETrue);
	A64Mon_Say("dpu planetest steps: %d/%d match (%d); boot framebuffer back: %d", ok, done, r < 0 ? r : 0, rr);
	}

static void Fill(STestBuf& aB, TInt aPixels, TUint32 aValue)
	{
	for (TInt i = 0; i < aPixels; ++i)
		aB.iLin[i] = aValue;
	Cache::SyncMemoryBeforeDmaWrite((TLinAddr)aB.iLin, aPixels * 4);
	}

// the second diagnosis, after steps showed every DMA plane differs whatever its pipe, format or stage:
// 1. full-screen solid colours, DMA2 over VIG0 vs the colour on VIG0 alone: values only, no position. "= vig0 #k"
//    names the colour whose VIG0 picture the DMA2 picture equals (a channel swap shows as another k; -1 none); first
//    with VIG0's CSC op mode as ABL left it (information), then with 0 (counted);
// 2. the background on DMA2 at full screen over the same background on VIG0, vs VIG0 alone;
// 3. a solid card at 100,100 over black, against the CPU's card moved by -2..2 px, then resized by -2..2 px;
// 4. the pipes' and LM_0's registers with DMA2 staged (bonito)
static void PlaneColors(TInt aHoldS)
	{
	SScene s;
	STestBuf full;
	memclr(&full, sizeof(full));
	TInt r = SceneOpen(s);
	if (r == KErrNone)
		{
		NKern::ThreadEnterCS();
		r = NewTestBuf(full, s.iW * s.iH * 4);
		NKern::ThreadLeaveCS();
		}
	if (r != KErrNone)
		{
		A64Mon_Say("dpu planetest colors: %d (-14: a channel is open)", r);
		if (r != KErrInUse)
			SceneClose(s, EFalse);
		return;
		}
	const TInt W = s.iW, H = s.iH, N = W * H;
	const TInt KCols = 7;
	static const TUint32 KCol[KCols] = { 0x808080, 0xff0000, 0x00ff00, 0x0000ff, 0x204080, 0xffffff, 0 };
	static const char* const KColName[KCols] = { "grey", "red", "green", "blue", "204080", "white", "black" };
	TUint32 dma[KCols][3], vig[KCols][3], a[3], b[3];
	TNeoDisplayHwPlane p[2];
	p[0] = s.iPl[0];
	SetPlane(p[1], full, W, EFalse, 0, 0, W, H, 0, 0, 255);
	TInt ok = 0, tests = 0;
	// pass 0: VIG0's CSC op mode as ABL left it (0x2 on the Pixel), information only; pass 1: 0 (Linux's, the default)
	for (TInt pass = 0; r == KErrNone && pass < 2; ++pass)
		{
		NeoDisplayHw_Option(KNeoDisplayOptVigCsc, pass ? 0 : -1);
		for (TInt c = 0; r == KErrNone && c < KCols; ++c)
			{
			Fill(full, N, 0xff000000 | KCol[c]);
			Fill(s.iRef, N, 0xff000000 | KCol[c]);
			if ((r = Shot(p, 2, dma[c], aHoldS)) == KErrNone)
				r = Shot(&s.iOne, 1, vig[c], aHoldS);
			}
		for (TInt c = 0; r == KErrNone && c < KCols; ++c)
			{
			TInt k = -1;
			for (TInt j = 0; j < KCols && k < 0; ++j)
				if (Same(dma[c], vig[j]))
					k = j;
			if (pass)
				ok += k == c, ++tests;
			A64Mon_Say("dpu colors %s full %s %06x: dma2 %08x/%08x h%x, vig0 %08x/%08x h%x: %s; = vig0 #%d",
				pass ? "csc 0" : "csc abl", KColName[c], KCol[c], dma[c][0], dma[c][1], dma[c][2], vig[c][0], vig[c][1],
				vig[c][2], k == c ? "MATCH" : "DIFFER", k);
			}
		}
	// 2: the background through DMA2 (full screen, stage 2) vs through VIG0
	p[1] = s.iPl[0];
	if (r == KErrNone && (r = Shot(p, 2, a, 0)) == KErrNone && (r = Shot(s.iPl, 1, b, 0)) == KErrNone)
		{
		ok += Same(a, b), ++tests;
		A64Mon_Say("dpu colors background on dma2 %08x/%08x h%x vs on vig0 %08x/%08x: %s", a[0], a[1], a[2], b[0], b[1],
			Same(a, b) ? "MATCH" : "DIFFER");
		}
	// 3: a 360x360 grey card at 100,100 over black (VIG0 shows the black full buffer)
	const TInt KX = 100, KY = 100, KS = Min(Min(W / 3, H / 6), Min(s.iBw[0], s.iBh[0]) - 4);
	Fill(full, N, 0xff000000);
	Fill(s.iB[0], s.iBw[0] * s.iBh[0], 0xff808080);
	TNeoDisplayHwPlane q[2];
	SetPlane(q[0], full, W, EFalse, 0, 0, W, H, 0, 0, 255);
	SetPlane(q[1], s.iB[0], s.iBw[0], EFalse, 0, 0, KS, KS, KX, KY, 255);
	TUint32 black[3] = { 0, 0, 0 };
	if (r == KErrNone && (r = Shot(q, 2, a, aHoldS)) == KErrNone)
		r = Shot(q, 1, black, 0);
	TInt mdx = 99, mdy = 99, mdw = 99, mdh = 99, tries = 0;
	TNeoDisplayHwPlane t[2] = { q[0], q[1] };
	for (TInt d = 0; r == KErrNone && d < 50 && mdx == 99 && mdw == 99; ++d)
		{
		TInt u = d % 25 / 5 - 2, v = d % 5 - 2;					// d < 25: moved by (u, v); else resized by (u, v)
		t[1] = q[1];
		if (d < 25)
			t[1].iX += u, t[1].iY += v;
		else
			t[1].iSrc.iWidth += u, t[1].iSrc.iHeight += v;
		Reference(s, t, 2, 0);
		if ((r = Shot(&s.iOne, 1, b, 0)) != KErrNone)
			break;
		++tries;
		if (Same(a, b))
			{
			if (d < 25)
				mdx = u, mdy = v;
			else
				mdw = u, mdh = v;
			}
		}
	if (r == KErrNone)
		{
		ok += mdx == 0 && mdy == 0, ++tests;
		A64Mon_Say("dpu colors card %dx%d at %d,%d over black (black alone %08x): dma2 %08x/%08x h%x; matches the cpu's"
			" moved by %d,%d, resized by %d,%d (99: none of %d)", KS, KS, KX, KY, black[0], a[0], a[1], a[2], mdx, mdy,
			mdw, mdh, tries);
		}
	// 4: the registers with a DMA2 plane staged
	if (r == KErrNone && (r = NeoDisplayHw_Commit(q, 2)) == KErrNone)
		NeoDisplayHw_Option(KNeoDisplayOptDump, 0);
	TInt rr = SceneClose(s, ETrue);
	NKern::ThreadEnterCS();
	if (rr == KErrNone)
		FreeTestBuf(full);
	NKern::ThreadLeaveCS();
	A64Mon_Say("dpu planetest colors: %d/%d match (%d); boot framebuffer back: %d", ok, tests, r, rr);
	}

void NeoDisplay_Monitor(TInt aArgc, const TPtrC8* aArg, const TUint64* aNum)
	{
	if (aArgc < 2)
		Status();
	else if (Eq(aArg[1], "vsynctest"))
		VsyncTest();
	else if (Eq(aArg[1], "presenttest"))
		PresentTest(aArgc >= 3 && aNum[2] > 0 && aNum[2] <= 3600 ? (TInt)aNum[2] : 120);
	else if (Eq(aArg[1], "planetest"))
		{
		TInt hold = 0;										// planetest [kick] [steps|colors] [secs]: secs (<= 30) shows each
		TBool steps = EFalse, colors = EFalse;				// picture longer
		for (TInt i = 2; i < aArgc; ++i)
			if (aArg[i].Length() && aArg[i][0] >= '0' && aArg[i][0] <= '9' && aNum[i] <= 30)
				hold = (TInt)aNum[i];
			else
				steps |= Eq(aArg[i], "steps"), colors |= Eq(aArg[i], "colors");
		if (colors)
			PlaneColors(hold);
		else if (steps)
			PlaneSteps(hold);
		else
			PlaneTest(hold);
		}
	else
		A64Mon_Say("dpu [vsynctest | presenttest [n] | planetest [steps | colors] [secs]]");
	}

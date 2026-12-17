// SPDX-License-Identifier: Apache-2.0
//
// a64_ramfb.cpp -- QEMU virt: show the display driver's RAM framebuffer on QEMU's ramfb device (run-qemu.sh
// -device ramfb), so QMP screendump and VNC see the screen. ramfb scans out guest RAM: the guest writes one config
// file, "etc/ramfb" (address, DRM fourcc, size, stride; big-endian), through fw_cfg's DMA interface (QEMU
// docs/specs/fw_cfg.rst and hw/display/ramfb.c). The framebuffer's BGRX bytes are XRGB8888 (fourcc "XR24").
// The NeoDisplay LDD's hardware here (neo_display_hw.h, display DP2): a Present copies its damage into that framebuffer
// with the CPU, and a 60 Hz timer is the frame boundary, so the user side has the phone's code path.
#include <kernel/kern_priv.h>
#include "board.h"
#include "neo_display_hw.h"

const TUint32 KFwCfgPhys = 0x09020000;					// virt's fw_cfg (hw/arm/virt.c VIRT_FW_CFG)
enum { EFwData = 0x00, EFwSelector = 0x08, EFwDma = 0x10 };
const TUint16 KFwCfgId = 0x0001, KFwCfgFileDir = 0x0019;
const TUint32 KFwIdDma = 1u << 1;
enum { EDmaError = 0x01, EDmaSelect = 0x08, EDmaWrite = 0x10 };
const TUint32 KFourccXrgb8888 = 0x34325258;			// 'X' 'R' '2' '4'

struct SDmaAccess { TUint32 iControl, iLength; TUint64 iAddress; };				// big-endian
struct SRamfbCfg { TUint64 iAddr; TUint32 iFourcc, iFlags, iWidth, iHeight, iStride; } __attribute__((packed));

static TLinAddr FwCfg() { return A64_Io(KFwCfgPhys); }

static void Select(TUint16 aKey)
	{
	*(volatile TUint16*)(FwCfg() + EFwSelector) = __builtin_bswap16(aKey);
	}

static void Read(TAny* aBuf, TInt aLen)
	{
	for (TInt i = 0; i < aLen; ++i)
		((TUint8*)aBuf)[i] = *(volatile TUint8*)(FwCfg() + EFwData);
	}

static TUint32 ReadBe32()
	{
	TUint32 v;
	Read(&v, 4);
	return __builtin_bswap32(v);
	}

// the fw_cfg item named aName, or 0
static TUint16 FindFile(const char* aName)
	{
	Select(KFwCfgFileDir);
	TUint32 n = ReadBe32();
	for (TUint32 i = 0; i < n; ++i)
		{
		struct { TUint32 iSize; TUint16 iSelect, iReserved; char iName[56]; } f;
		Read(&f, sizeof(f));
		TInt k = 0;
		while (aName[k] && f.iName[k] == aName[k])
			++k;
		if (!aName[k] && !f.iName[k])
			return __builtin_bswap16(f.iSelect);
		}
	return 0;
	}

static const char* Scanout(TPhysAddr aFb, TInt aWidth, TInt aHeight, TInt aStride)
	{
	Select(KFwCfgId);
	TUint32 id;
	Read(&id, 4);										// little-endian, unlike the file directory
	if (!(id & KFwIdDma))
		return "no fw_cfg DMA";
	TUint16 key = FindFile("etc/ramfb");
	if (!key)
		return "no etc/ramfb (run-qemu.sh adds -device ramfb)";
	// the access descriptor and the config, in one non-cached page the device reads by physical address
	TPhysAddr phys;
	DPlatChunkHw* chunk = NULL;
	NKern::ThreadEnterCS();
	TInt r = Epoc::AllocPhysicalRam(4096, phys);
	if (r == KErrNone && (r = DPlatChunkHw::New(chunk, phys, 4096, EMapAttrSupRw | EMapAttrBufferedNC)) != KErrNone)
		Epoc::FreePhysicalRam(phys, 4096);
	NKern::ThreadLeaveCS();
	if (r != KErrNone)
		return "no DMA page";
	volatile SDmaAccess* dma = (volatile SDmaAccess*)chunk->LinearAddress();
	SRamfbCfg* cfg = (SRamfbCfg*)(chunk->LinearAddress() + 64);
	cfg->iAddr = __builtin_bswap64((TUint64)aFb);
	cfg->iFourcc = __builtin_bswap32(KFourccXrgb8888);
	cfg->iFlags = 0;
	cfg->iWidth = __builtin_bswap32((TUint32)aWidth);
	cfg->iHeight = __builtin_bswap32((TUint32)aHeight);
	cfg->iStride = __builtin_bswap32((TUint32)aStride);
	dma->iControl = __builtin_bswap32(((TUint32)key << 16) | EDmaSelect | EDmaWrite);
	dma->iLength = __builtin_bswap32(sizeof(SRamfbCfg));
	dma->iAddress = __builtin_bswap64((TUint64)(phys + 64));
	__e32_memory_barrier();
	*(volatile TUint64*)(FwCfg() + EFwDma) = __builtin_bswap64((TUint64)phys);	// starts the transfer
	for (TInt i = 0; i < 1000000 && (__builtin_bswap32(dma->iControl) & ~EDmaError); ++i)
		{}
	TUint32 control = __builtin_bswap32(dma->iControl);
	if (control & ~EDmaError)
		return "fw_cfg DMA did not finish";				// the device may still read the page: keep it
	NKern::ThreadEnterCS();								// done: QEMU copied the config and keeps no pointer to it
	chunk->Close(NULL);
	Epoc::FreePhysicalRam(phys, 4096);
	NKern::ThreadLeaveCS();
	return control ? "fw_cfg DMA failed" : NULL;
	}

void A64Display_Scanout(TPhysAddr aFb, TInt aWidth, TInt aHeight, TInt aStride)
	{
	const char* err = Scanout(aFb, aWidth, aHeight, aStride);
	if (err)
		Kern::Printf("[ramfb] %s", err);
	else
		Kern::Printf("[ramfb] %dx%d XR24 at %08x: QMP screendump and VNC show it", aWidth, aHeight, aFb);
	}

// ---- the NeoDisplay LDD's hardware (display DP2)

TLinAddr A64_FbLinear();										// a64_display.cpp: the framebuffer ramfb shows
static void FrameTimerFn(TAny*);
static NTimer FrameTimer(FrameTimerFn, NULL);
static TInt VsyncUsers;
static TUint64 FrameNext;									// the next boundary, in timestamp ticks

static TInt TicksUntil(TUint64 aWhen)						// nanokernel ticks from now until aWhen (at least 1)
	{
	TUint64 now = NKern::Timestamp();
	TUint64 us = aWhen > now ? (aWhen - now) * 1000000 / NKern::TimestampFrequency() : 0;
	TInt t = (TInt)(us / NKern::TickPeriod());
	return t > 0 ? t : 1;
	}

static void FrameTimerFn(TAny*)
	{
	NeoDisplay_Frame(NKern::Timestamp(), ETrue);				// a Present's copy was done when it was made
	FrameNext += NKern::TimestampFrequency() / 60;
	if (VsyncUsers)
		FrameTimer.Again(TicksUntil(FrameNext));					// 60 Hz on average, on the tick grid
	}

TInt NeoDisplayHw_Info(TNeoDisplayHwInfo& aInfo)
	{
	if (!A64_FbLinear())
		return KErrNotReady;
	aInfo.iWidth = A64_FbWidth, aInfo.iHeight = A64_FbHeight, aInfo.iRefreshMilliHz = 60000;
	aInfo.iCaps = KNeoDisplayCapPlanes;
	return KErrNone;
	}

TInt NeoDisplayHw_Vsync(TBool aOn)							// thread context (the LDD's lock or the monitor), counted
	{
	if (aOn && VsyncUsers++ == 0)
		{
		FrameNext = NKern::Timestamp() + NKern::TimestampFrequency() / 60;
		FrameTimer.OneShot(TicksUntil(FrameNext));
		}
	else if (!aOn && VsyncUsers > 0 && --VsyncUsers == 0)
		FrameTimer.Cancel();
	return KErrNone;
	}

// shortcut: the damage is copied at once, in the caller's thread (no tearing to avoid on QEMU)
void NeoDisplayHw_Present(TPhysAddr, TLinAddr aKern, TUint32 aStride, const TNeoDisplayRect& aD)
	{
	TUint8* fb = (TUint8*)A64_FbLinear();
	for (TInt y = aD.iY; y < aD.iY + aD.iHeight; ++y)
		memcpy(fb + y * A64_FbStride + aD.iX * 4, (const TUint8*)aKern + y * aStride + aD.iX * 4, aD.iWidth * 4);
	}

TInt NeoDisplayHw_Restore() { return KErrNone; }				// the framebuffer is the boot one: it keeps the last frame

// DP3: the plane list composed by the CPU into the framebuffer at once; Commit(NULL, 0) leaves the last picture (the
// window server repaints over it, as after a channel closes)
// the composer takes the crop 1:1 (no video caps here: the LDD sends no scaled or NV12 plane)
TInt NeoDisplayHw_Check(const TNeoDisplayHwPlane* aPlanes, TInt aCount)
	{
	TInt w = A64_FbWidth, h = A64_FbHeight;
	if (!A64_FbLinear() || aCount < 0 || aCount > KNeoDisplayHwMaxPlanes)
		return KErrArgument;
	for (TInt i = 0; i < aCount; ++i)
		{
		const TNeoDisplayHwPlane& p = aPlanes[i];
		const TNeoDisplayRect& s = p.iSrc;
		if ((p.iFormat != KNeoDisplayFormatXrgb8888 && p.iFormat != KNeoDisplayFormatArgb8888) || p.iAlpha > 255 ||
			!NeoDisplay_Fits(s.iX, s.iWidth, p.iStride / 4) || !NeoDisplay_Fits(s.iY, s.iHeight, KMaxTInt) ||
			!NeoDisplay_Fits(p.iX, s.iWidth, w) || !NeoDisplay_Fits(p.iY, s.iHeight, h))
			return KErrArgument;
		}
	return KErrNone;
	}

TInt NeoDisplayHw_Commit(const TNeoDisplayHwPlane* aPlanes, TInt aCount)
	{
	TInt w = A64_FbWidth, h = A64_FbHeight;
	TInt r = NeoDisplayHw_Check(aPlanes, aCount);
	if (r != KErrNone)
		return r;
	if (aCount)
		NeoDisplay_Compose((TUint32*)A64_FbLinear(), A64_FbStride, w, h, aPlanes, aCount, 0);
	return KErrNone;
	}

TInt NeoDisplayHw_Signature(TUint32* aSig)						// FNV-1a over the visible pixels, twice; no health
	{
	const TUint8* fb = (const TUint8*)A64_FbLinear();
	if (!fb)
		return KErrNotReady;
	TUint32 h = 2166136261u;
	for (TInt y = 0; y < A64_FbHeight; ++y)
		{
		const TUint32* row = (const TUint32*)(fb + y * A64_FbStride);
		for (TInt x = 0; x < A64_FbWidth; ++x)
			h = (h ^ (row[x] & 0xffffff)) * 16777619u;			// the X byte isn't shown
		}
	aSig[0] = aSig[1] = h, aSig[2] = 0;
	return KErrNone;
	}

void Dpu_Monitor(TInt aArgc, const TPtrC8* aArg, const TUint64* aNum)	// "dpu" on QEMU: the LDD's state and tests
	{
	NeoDisplay_Monitor(aArgc, aArg, aNum);
	}

// DP4: the LDD's stack, composed at once like a Present's copy (the frame timer reports every frame latched)
TInt NeoDisplayHw_Planes(const TNeoDisplayHwPlane* aPlanes, TInt aCount)
	{
	return aCount > 0 ? NeoDisplayHw_Commit(aPlanes, aCount) : KErrArgument;
	}

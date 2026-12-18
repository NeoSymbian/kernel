// SPDX-License-Identifier: Apache-2.0
// neo_display.h -- the NeoDisplay LDD's user interface, v1 (docs hardware/display.md DP2).
//
// "NeoDisplay": one channel at a time, for the process that owns the screen (SYSSTART); a second open fails with
// KErrInUse. Opening needs ECapabilityMultimediaDD (Symbian's capability for display, sound and camera drivers).
// While a channel is open its presented buffer is what the screen shows; when it closes (or its process dies) the
// screen goes back to the boot framebuffer (the display HAL's, which the kernel console and the 2010 direct-draw
// clients use) and the channel's buffers are freed once the display no longer reads them.
//
// Buffers are shared chunks, physically contiguous, mapped cached in the caller (as neo_gpu.h's buffers): a buffer is
// a chunk handle opened in the caller's process plus a kernel-side physical address. Present(buffer, damage) cleans
// the damage from the CPU's caches and arms a flip that the display takes at its next frame boundary. One Present is
// in flight at a time: a second one before the first is on screen fails with KErrNotReady (wait with
// NotifyPresented). Every buffer except the one on screen and the one in flight is free for the CPU.
//
// Kernel (ILP32 AArch64) and user (AArch32) both have 32-bit pointers; every struct has fixed-width fields and 8-byte
// alignment, so one layout serves both. Mirrored in e32-rs crates/e32-sys: change both together and bump
// KNeoDisplayVersion.
#ifndef NEO_DISPLAY_H
#define NEO_DISPLAY_H

#include <e32def.h>

const TInt KNeoDisplayVersion = 1;							// TVersion(1, 0, 0) at DoCreate
_LIT(KNeoDisplayName, "NeoDisplay");

// DoControl(function, a1, a2): a1 points at the op's struct (in/out) unless noted; a2 unused.
enum TNeoDisplayControl
	{
	ENeoDisplayGetInfo = 1,									// TNeoDisplayInfo (out)
	ENeoDisplayBufferAlloc,									// TNeoDisplayBuffer: in iFormat (0 = the display's), iStride, iHeight,
															// iFlags; out the rest
	ENeoDisplayBufferImport,								// TNeoDisplayBuffer: in iChunk, iOffset, iStride, iFormat; out iId,
															// iSize. The chunk (any process's shared chunk, e.g. a GPU buffer
															// from ENeoGpuGemExport) must be physically contiguous over
															// iOffset .. iOffset + iStride * height: else KErrNotSupported
	ENeoDisplayBufferFree,									// a1 = buffer id (by value); KErrInUse while shown or pending
	ENeoDisplayPresent,										// TNeoDisplayPresent: in iBuffer, iDamage; out iSerial. KErrNotReady:
															// the last Present isn't on screen yet
	ENeoDisplayGetFrame,									// TNeoDisplayFrame (out): the last frame boundary, the serial shown
	ENeoDisplayCommit,										// DP4, with KNeoDisplayCapPlanes: TNeoDisplayCommit: in iCount, iPlanes;
															// out iSerial. a2 = the caller's sizeof(TNeoDisplayPlane): 0 is
															// DP4's (no iDstWidth/iDstHeight). A plane stack instead of one buffer, shown and
															// counted like a Present (the same serials; KErrNotReady while the
															// last Present or Commit isn't on screen, with the iClean
															// rectangles already cleaned: retry with them empty). The next Present after
															// a Commit shows that buffer alone again. KErrArgument: a bad
															// count, buffer, format, alpha, or a plane off the screen.
															// With KNeoDisplayCapQueue, one more Commit queues behind the
															// one in flight (KErrNone, its serial): the frame boundary that
															// reports the first on screen arms it, so it takes the next
															// frame. KErrNotReady then only while both are taken
	};

// DoRequest(function, status, a1): asynchronous ops, one of each outstanding (a second: KErrInUse). Both complete
// with KErrNone and fill *a1 (TNeoDisplayFrame, out) at a frame boundary; KErrCancel on DoCancel or channel close.
enum TNeoDisplayRequest
	{
	ENeoDisplayNotifyVsync = 1,								// the next frame boundary
	ENeoDisplayNotifyPresented = 2,							// a1->iSerial (in): the first frame boundary at which that Present
															// (or a later one) is on screen; at once if it already is
	};
const TUint KNeoDisplayCancelVsync = 1, KNeoDisplayCancelPresented = 2;	// DoCancel mask bits

const TInt KNeoDisplayMaxBuffers = 12;						// allocated + imported, per channel (3 before DP4, 8 before DP5)
const TUint32 KNeoDisplayFormatXrgb8888 = 0x34325258;		// DRM fourcc 'XR24': 32 bpp, B G R x in memory; v1's only format
// DP5, with KNeoDisplayCapVideo: DRM fourcc 'NV12', 8-bit 4:2:0: iHeight lines of Y (iStride bytes each), then
// iHeight / 2 lines of interleaved Cb Cr (iStride bytes each) right after them
const TUint32 KNeoDisplayFormatNv12 = 0x3231564e;

// TNeoDisplayInfo iCaps
const TUint32 KNeoDisplayCapVsyncIrq = 0x1;					// frame boundaries come from the display (else a timer: QEMU virt)
const TUint32 KNeoDisplayCapScanout = 0x2;					// Present scans the buffer out (else the driver copies its damage)
const TUint32 KNeoDisplayCapImport = 0x4;					// ENeoDisplayBufferImport works
const TUint32 KNeoDisplayCapPlanes = 0x8;					// ENeoDisplayCommit works (DP4), up to iPlanes planes
const TUint32 KNeoDisplayCapCleanFirst = 0x10;				// a Commit's KErrNotReady has cleaned its iClean (dp4-miss)
const TUint32 KNeoDisplayCapQueue = 0x20;					// a Commit can queue behind the one in flight (dp4-miss)
const TUint32 KNeoDisplayCapVideo = 0x40;					// DP5: one plane of a Commit (not plane 0) may be NV12 and/or scaled
															// (iDstWidth/iDstHeight): bonito's VIG1, QSEED3 bilinear + CSC

struct TNeoDisplayInfo
	{
	TUint32 iWidth, iHeight;								// pixels
	TUint32 iStride;										// bytes per line of an allocated buffer
	TUint32 iFormat;										// KNeoDisplayFormatXrgb8888
	TUint32 iRefreshMilliHz;								// 60000
	TUint32 iPlanes;										// 1, or KNeoDisplayMaxPlanes with KNeoDisplayCapPlanes
	TUint32 iCaps;
	TUint32 iMaxBuffers;									// KNeoDisplayMaxBuffers
	};

struct TNeoDisplayBuffer
	{
	TUint32 iId;											// 0 .. iMaxBuffers - 1
	TInt32 iChunk;											// a chunk handle in the caller's process (alloc: out, import: in)
	TUint32 iOffset;										// the first pixel's offset in the chunk (alloc: 0)
	TUint32 iStride;										// bytes per line, >= width * 4, a multiple of 4 (alloc: in, 0 =
															// width * 4; a kernel before GX8 ignores it: read it back). With
															// iHeight != 0 (DP5) any multiple of 4 (NV12: of 64), <= 64 KB
	TUint32 iSize;											// bytes the display reads: iStride * height (NV12: * 3 / 2)
	TUint32 iFormat;
	TUint32 iFlags;											// in: KNeoDisplayBufferWc (alloc); out: as allocated
	TUint32 iHeight;										// DP5, in: the buffer's lines, 0 = the screen's (NV12: even, not 0);
															// out: its lines (0 from a kernel before DP5: the screen's)
	};
const TUint32 KNeoDisplayBufferWc = 0x1;					// DP5 alloc: mapped write-combined (no caches: Commit's iClean isn't
															// needed, the CPU writes reach memory as they are; slow to read)

struct TNeoDisplayRect { TInt32 iX, iY, iWidth, iHeight; };	// iWidth or iHeight 0: the whole buffer

// iDamage: every pixel the CPU wrote into this buffer since it was last presented (it is cleaned from the caches;
// QEMU virt copies it). It must also cover what differs from the frame on screen.
struct TNeoDisplayPresent
	{
	TUint32 iBuffer;
	TUint32 iSerial;										// out: 1, 2, 3, ... per channel
	TNeoDisplayRect iDamage;
	};

struct TNeoDisplayFrame
	{
	TUint64 iFrame;											// a running count of frame boundaries (it rises only while vsync runs)
	TUint64 iTimeNs;										// when: the generic timer (User::FastCounter's clock) in ns
	TUint32 iSerial;										// in: NotifyPresented's serial; out: the serial on screen (0: none)
	TUint32 iPad;											// out: iFrame's low 32 bits when iSerial was reported on screen
	};

// DP4: planes. A commit replaces the whole stack, bottom plane first. A plane shows its crop at (iX, iY), inside the
// screen: 1:1, or (DP5, KNeoDisplayCapVideo) scaled to iDstWidth x iDstHeight. Plane 0 covers the whole screen (crop
// = the screen's size, at 0, 0; bonito: VIG0, the others go to the DMA pipes, a video plane to VIG1). Opaque formats
// blend by the plane alpha; ARGB by its pixels' alpha too. A video plane (NV12 or scaled; one per stack): an NV12
// crop's x, y, width and height are even; bonito scales by 1/4 to 20.
const TInt KNeoDisplayMaxPlanes = 4;
const TUint32 KNeoDisplayFormatArgb8888 = 0x34325241;		// DRM fourcc 'AR24': B G R A in memory
const TUint32 KNeoDisplayPlanePremultiplied = 0x1;			// iFlags: ARGB colours already multiplied by their alpha
const TUint32 KNeoDisplayPlaneBt709 = 0x2;					// iFlags (NV12): BT.709 limited range (else BT.601 limited range)
struct TNeoDisplayPlane
	{
	TUint32 iBuffer;										// a buffer id
	TUint32 iFormat;										// KNeoDisplayFormatXrgb8888, KNeoDisplayFormatArgb8888 or (DP5)
															// KNeoDisplayFormatNv12 (the buffer's format)
	TNeoDisplayRect iSrc;									// the crop, in buffer pixels (no "whole buffer" shorthand)
	TInt32 iX, iY;											// where the crop's top left goes on the screen
	TUint32 iAlpha;											// plane alpha, 0..255
	TUint32 iFlags;
	TNeoDisplayRect iClean;									// what the CPU wrote into this buffer since it was last
															// shown (buffer pixels; cleaned from the caches first, as a
															// Present's damage; NV12: its rows of both planes); iWidth or
															// iHeight 0: nothing
	TInt32 iDstWidth, iDstHeight;							// DP5 (a2 != 0): the size on screen; 0, 0: the crop's (no scaling)
	};

struct TNeoDisplayCommit
	{
	TUint32 iCount;											// 1 .. KNeoDisplayMaxPlanes
	TUint32 iSerial;										// out, as TNeoDisplayPresent's
	TNeoDisplayPlane iPlanes[KNeoDisplayMaxPlanes];
	};

#endif

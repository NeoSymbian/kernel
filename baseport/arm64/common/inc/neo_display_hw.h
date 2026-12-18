// SPDX-License-Identifier: Apache-2.0
// neo_display_hw.h -- what the generic NeoDisplay LDD (d_display.cpp) asks of a board's display: the PDD-like hook.
// bonito: qcom_dpu.cpp (VIG0 flips under autorefresh, the MDSS interrupt); QEMU virt: a64_ramfb.cpp (a CPU copy into
// the ramfb framebuffer, a 60 Hz timer). d_display.cpp's weak defaults say "no display": the channel won't open.
#ifndef NEO_DISPLAY_HW_H
#define NEO_DISPLAY_HW_H
#include "neo_display.h"

struct TNeoDisplayHwInfo { TUint32 iWidth, iHeight, iRefreshMilliHz, iCaps; };

TInt NeoDisplayHw_Info(TNeoDisplayHwInfo& aInfo);			// KErrNone: this board has a display the LDD can drive
TInt NeoDisplayHw_Vsync(TBool aOn);						// frame boundaries on/off (thread); while on, the board calls
															// NeoDisplay_Frame once per frame
// thread context: show this buffer from the next frame boundary on (bonito: SRC0 + FLUSH; virt: copies aDamage)
void NeoDisplayHw_Present(TPhysAddr aPhys, TLinAddr aKern, TUint32 aStride, const TNeoDisplayRect& aDamage);
// thread context, may sleep: back to the boot framebuffer; KErrNone once the display no longer reads the last
// presented buffer (else the caller must not free it)
TInt NeoDisplayHw_Restore();

// DP3: planes. A commit replaces the whole plane stack, bottom plane first, and is on screen when it returns KErrNone.
// No scaling: a plane shows its crop 1:1 at (iX, iY). Kernel-side only for now; the uAPI's plane list comes with DP4.
const TInt KNeoDisplayHwMaxPlanes = KNeoDisplayMaxPlanes;	// formats and flags: neo_display.h
struct TNeoDisplayHwPlane
	{
	TPhysAddr iPhys;										// the buffer's first pixel (the display reads it)
	TLinAddr iKern;											// the same, mapped in the kernel (the CPU composer reads it)
	TUint32 iStride;										// bytes per line
	TUint32 iFormat;										// KNeoDisplayFormatXrgb8888 or KNeoDisplayFormatArgb8888
	TNeoDisplayRect iSrc;									// the crop, in buffer pixels
	TInt32 iX, iY;											// where the crop's top left goes on the screen
	TUint32 iAlpha;											// plane alpha, 0..255
	TUint32 iFlags;
	TPhysAddr iPhysUv;										// DP5, NV12: the Cb Cr plane's first byte (iStride per line)
	TInt32 iDstWidth, iDstHeight;							// DP5: the size on screen (0, 0: the crop's)
	};
// thread context, the caller owns the screen (not while the LDD's channel is open); aCount 0: the boot framebuffer
// back as the board found it. KErrArgument: a plane off the screen or a bad format
TInt NeoDisplayHw_Commit(const TNeoDisplayHwPlane* aPlanes, TInt aCount);
// DP4, the LDD's channel (thread context, its lock held): arm this stack for the next frame boundary, as Present arms
// a buffer (NeoDisplay_Frame's aLatched says when it is on screen). The board sets KNeoDisplayCapPlanes in its Info
// when it has this. KErrArgument: a plane the board can't show; KErrNotReady: not its pipeline
TInt NeoDisplayHw_Planes(const TNeoDisplayHwPlane* aPlanes, TInt aCount);
// DP5, any context, no side effects: KErrNone if NeoDisplayHw_Planes would take this stack (the LDD checks before it
// queues one, so a queued stack never fails at the frame boundary), else KErrArgument
TInt NeoDisplayHw_Check(const TNeoDisplayHwPlane* aPlanes, TInt aCount);
// [aPos, aPos + aLen) inside [0, aMax), without the sum (a user's iX + iWidth can wrap past KMaxTInt)
inline TBool NeoDisplay_Fits(TInt aPos, TInt aLen, TInt aMax)
	{
	return aPos >= 0 && aLen > 0 && aLen <= aMax && aPos <= aMax - aLen;
	}
// thread context: what the screen shows now, as three words: [0] and [1] the picture twice (bonito: LM_0's MISR CRC
// over two frames; virt: a hash of the framebuffer), equal pictures give equal words; [2] health since the last commit
// (bonito: bit 0 an INTF_1 underrun, bits 1/2 VBIF pending/source errors, bit 3 the MISR not done; virt: 0)
TInt NeoDisplayHw_Signature(TUint32* aSig);
// thread context, for diagnosis (planetest steps): KNeoDisplayOptInfo returns a board word (bonito: LM_0's
// LM_OP_MODE); KNeoDisplayOptPipes sets which pipe takes plane i (bonito: nibble i, 0 VIG0, 1-3 DMA0-2; 0 = default);
// KNeoDisplayOptLmOp sets LM_OP_MODE's low bits for the following commits (-1: ABL's); KNeoDisplayOptDump prints the
// pipes' and LM_0's registers (bonito); KNeoDisplayOptVigCsc sets VIG0's CSC op mode for RGB planes (bonito; default 0
// as Linux, -1: ABL's). KErrNotSupported elsewhere
enum { KNeoDisplayOptInfo, KNeoDisplayOptPipes, KNeoDisplayOptLmOp, KNeoDisplayOptDump, KNeoDisplayOptVigCsc };
TInt NeoDisplayHw_Option(TInt aKey, TInt aValue);
// the CPU composer (d_display.cpp): aPlanes over black into aDst, 0xff in every alpha byte. aRound: how a blend of
// colours s over d with alpha a rounds: 0 (s*a + d*(255-a) + 127) / 255, 1 the same truncated, 2 a' = a + (a >> 7)
// and (s*a' + d*(256-a')) >> 8, 3 the same + 128 before the shift
void NeoDisplay_Compose(TUint32* aDst, TUint32 aStride, TInt aWidth, TInt aHeight, const TNeoDisplayHwPlane* aPlanes,
	TInt aCount, TInt aRound);

// the monitor's "shot" (thread context): each line of the screen as the display shows it, XRGB, top first, composed by
// the CPU from the last plane stack armed; KErrNotFound when no channel drives the display (the boot framebuffer shows)
typedef void (*TNeoDisplayShotLine)(const TUint32* aRow, TInt aY, TInt aWidth, TInt aHeight, TAny* aArg);
TInt NeoDisplay_Shot(TNeoDisplayShotLine aLine, TAny* aArg);

// from the board, interrupt or thread context: a frame boundary at aTimestamp (NKern::Timestamp), aLatched = the last
// NeoDisplayHw_Present is the one on screen
void NeoDisplay_Frame(TUint64 aTimestamp, TBool aLatched);
// the monitor's "dpu" for the generic part: no argument = the channel's state; vsynctest; presenttest; planetest
void NeoDisplay_Monitor(TInt aArgc, const TPtrC8* aArg, const TUint64* aNum);
#endif

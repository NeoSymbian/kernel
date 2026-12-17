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

// from the board, interrupt or thread context: a frame boundary at aTimestamp (NKern::Timestamp), aLatched = the last
// NeoDisplayHw_Present is the one on screen
void NeoDisplay_Frame(TUint64 aTimestamp, TBool aLatched);
// the monitor's "dpu" for the generic part: no argument = the channel's state; vsynctest; presenttest
void NeoDisplay_Monitor(TInt aArgc, const TPtrC8* aArg, const TUint64* aNum);
#endif

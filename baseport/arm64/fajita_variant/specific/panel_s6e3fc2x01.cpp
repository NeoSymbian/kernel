// SPDX-License-Identifier: Apache-2.0
// panel_s6e3fc2x01.cpp -- the OnePlus 6T's Samsung S6E3FC2X01 OLED panel (command mode, DSI0): brightness, sleep and
// wake (docs fajita.md OP8). ABL powers and initialises it; we never cut its supplies or reset it.
// Sequences: the phone's own device tree (dsi_samsung_s6e3fc2x01_cmd: qcom,mdss-dsi-{on,post-panel-on,off}-command,
// bl_ctrl_dcs with 10-bit levels 1..1023). Standard DCS commands there sit inside Samsung's key pair 9f a5 a5 ...
// 9f 5a 5a, vendor writes inside f0 5a 5a ... f0 a5 a5.
#include <kernel/kern_priv.h>
#include "qcom_dsi.h"

static const TInt KMaxBrightness = 1023;

// a list of DCS writes, each: its length, the wait after it (ms), its bytes; a length of 0 ends the list
static TInt Send(const TUint8* aList)
	{
	for (TInt r; *aList; aList += 2 + *aList)
		{
		if ((r = Dsi_DcsWrite(aList + 2, *aList)) != KErrNone)
			return r;
		if (aList[1])
			NKern::Sleep(NKern::TimerTicks(aList[1]));
		}
	return KErrNone;
	}

// the DT's off-command as it is
static const TUint8 KOff[] = {
	3, 0, 0x9f, 0xa5, 0xa5,
	1, 10, 0x28,										// display off
	3, 16, 0xf0, 0x5a, 0x5a,
	2, 0, 0xb0, 0x50,
	2, 0, 0xb9, 0x82,
	3, 16, 0xf0, 0xa5, 0xa5,
	1, 0, 0x10,											// sleep in
	3, 0, 0x9f, 0x5a, 0x5a,
	3, 0, 0xf0, 0x5a, 0x5a,
	2, 0, 0xb0, 0x05,
	2, 0, 0xf4, 0x01,
	3, 150, 0xf0, 0xa5, 0xa5,
	0 };

// shortcut: wake sends the on-command's sleep out and TE on, then the post-on display on, not the vendor init between
// them (f0/fc/b0/eb/e8/b7/e3/ed/b1/b3 writes): sleep-in keeps the panel's registers while its supplies stay on. Send
// the full on-command if wake ever shows wrong colours or timing.
static const TUint8 KOn[] = {
	3, 0, 0x9f, 0xa5, 0xa5,
	1, 10, 0x11,										// sleep out
	3, 0, 0x9f, 0x5a, 0x5a,
	3, 0, 0x9f, 0xa5, 0xa5,
	2, 0, 0x35, 0x00,									// TE on (it paces the frame refresh)
	3, 120, 0x9f, 0x5a, 0x5a,
	3, 0, 0x9f, 0xa5, 0xa5,
	1, 0, 0x29,											// display on
	3, 0, 0x9f, 0x5a, 0x5a,
	0 };

TInt A64Panel_MaxBrightness() { return KMaxBrightness; }

TInt A64Panel_Brightness(TInt aLevel)
	{
	if (aLevel < 0 || aLevel > KMaxBrightness)
		return KErrArgument;
	if (aLevel == 0)
		aLevel = 1;										// the DT's minimum
	const TUint8 c[3] = { 0x51, (TUint8)(aLevel >> 8), (TUint8)aLevel };	// 10 bits, high byte first
	return Dsi_DcsWrite(c, 3);
	}

TInt A64Panel_Power(TBool aOn) { return Send(aOn ? KOn : KOff); }

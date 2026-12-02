// SPDX-License-Identifier: Apache-2.0
// fajita_charger.cpp -- runs fajita_battery.cpp's ChargerTick at boot and then every 10 s, on its own thread: the
// gauge's I2C and PMI8998's SPMI calls block, so not on DfcQue0 (docs fajita.md OP9, the charging fix).
#include <kernel/kern_priv.h>

void ChargerTick();

static const TInt KTickMs = 10000;
static TDynamicDfcQue* ChargerQ;
static void TickDfcFn(TAny*);
static TDfc TickDfc(TickDfcFn, NULL, 1);
static void TickTimerFn(TAny*) { TickDfc.Add(); }
static NTimer TickTimer(TickTimerFn, NULL);

static void TickDfcFn(TAny*)
	{
	ChargerTick();
	TickTimer.OneShot(NKern::TimerTicks(KTickMs));		// not Again(): a slow tick must not leave it in the past
	}

void A64StartCharger()
	{
	_LIT(KName, "ChargerQ");
	NKern::ThreadEnterCS();
	TInt r = Kern::DynamicDfcQCreate(ChargerQ, 24, KName);
	NKern::ThreadLeaveCS();
	if (r != KErrNone)
		{
		Kern::Printf("[charger] no queue: %d; the charge current stays as ABL left it", r);
		return;
		}
	TickDfc.SetDfcQ(ChargerQ);
	TickDfc.Enque();
	}

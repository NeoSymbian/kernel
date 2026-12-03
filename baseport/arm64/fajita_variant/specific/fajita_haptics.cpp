// SPDX-License-Identifier: Apache-2.0
//
// fajita_haptics.cpp -- the OnePlus 6T's vibration motor (docs fajita.md OP12b): the PMI8998's LRA haptics block, SPMI
// SID 3 at 0xc000 (DTB qcom,haptics@c000 "qcom,qpnp-haptics"). The block is already set up as the DTB asks when we get
// it (read 2026-12-03: CFG1 0 = LRA, CFG2 0 = sine, SEL 0 = direct, VMAX 0x24 = 2088 mV, ILIM 0 = 400 mA, RATE 0x353 =
// 4255 us), so a pulse is only: VMAX for the amplitude (never above the DTB's 2088 mV), EN_CTL on, PLAY on; a timer
// stops it. Register offsets are facts from Linux qpnp-haptic (read, not copied).
// The owner allows PMI8998 writes in the haptics block only (0xc000-0xc0ff, 2026-12-03): Write() refuses anything else.
#include <kernel/kern_priv.h>
#include "board.h"
#include "a64_mutex.h"
#include "a64_device.h"
#include "qcom_spmi.h"

const TUint KSid = 3, KBase = 0xc000;
const TUint KType = 0x04, KStatus = 0x0a, KEnCtl = 0x46, KVmax = 0x51, KPlay = 0x70;
const TUint8 KTypeHaptics = 0x15;
const TInt KVmaxMaxCode = 18;									// 18 x 116 mV = 2088 mV, the DTB's qcom,vmax-mv

static DMutex* Lock;
static NFastMutex InitLock;
static TBool Ready, Running;
static TInt LastError;
static TUint32 Deadline;
static TDynamicDfcQue* Queue;
static void StopFn(TAny*);
static TDfc StopDfc(StopFn, NULL, 1);
static void TimerFn(TAny*) { StopDfc.Add(); }
static NTimer Timer(TimerFn, NULL);

static TInt Write(TUint aReg, TUint8 aValue)
	{
	if (aReg > 0xff)
		return KErrAccessDenied;								// only the haptics block (the owner's rule)
	TInt r = Spmi_Write(KSid, KBase + aReg, aValue);
	return r < 0 ? r : KErrNone;
	}

static TInt Probe()
	{
	if (Ready)
		return KErrNone;
	TInt type = Spmi_Read(KSid, KBase + KType);
	if (type < 0)
		return type;
	if (type != KTypeHaptics)
		return KErrNotSupported;
	Kern::Printf("[haptic] PMI8998 haptics: subtype %x, vmax %x, status %x", Spmi_Read(KSid, KBase + 0x05),
		Spmi_Read(KSid, KBase + KVmax), Spmi_Read(KSid, KBase + KStatus));
	Ready = ETrue;
	return KErrNone;
	}

static TInt Stop()
	{
	if (!Ready)
		return KErrNone;
	TInt r = Write(KPlay, 0);
	TInt r2 = Write(KEnCtl, 0);
	Running = EFalse;
	return r != KErrNone ? r : r2;
	}

static void StopFn(TAny*)
	{
	NKern::ThreadEnterCS();
	Kern::MutexWait(*Lock);
	TInt left = (TInt)(Deadline - NKern::TickCount());
	if (Running && left > 0)
		Timer.OneShot(left);									// an old queued stop must not truncate a newer pulse
	else if (Running)
		LastError = Stop();
	Kern::MutexSignal(*Lock);
	NKern::ThreadLeaveCS();
	}

TInt A64Haptic_Control(TInt aMs, TInt aAmplitude)
	{
	if (aMs < 0 || aMs > 2000 || aAmplitude < 0 || aAmplitude > 127)
		return KErrArgument;
	TInt r = A64Mutex_Init(Lock, InitLock, _L("Haptic"), KMutexOrdGeneral2);
	if (r != KErrNone)
		return r;
	NKern::ThreadEnterCS();
	Kern::MutexWait(*Lock);
	Timer.Cancel();
	if (!aMs || !aAmplitude)
		r = Stop();
	else
		{
		if (!Queue)
			{
			r = Kern::DynamicDfcQCreate(Queue, 24, _L8("HapticStop"));
			if (r == KErrNone)
				StopDfc.SetDfcQ(Queue);
			}
		if (r == KErrNone)
			r = Probe();
		TInt code = Max(1, (KVmaxMaxCode * aAmplitude + 63) / 127);	// amplitude 127 = the DTB's 2088 mV
		if (r == KErrNone)
			r = Write(KVmax, (TUint8)(code << 1));
		if (r == KErrNone)
			r = Write(KEnCtl, 0x80);
		if (r == KErrNone)
			r = Write(KPlay, 0x80);
		if (r == KErrNone)
			{
			Running = ETrue;
			TInt ticks = Max(1, NKern::TimerTicks(aMs));
			Deadline = NKern::TickCount() + ticks;
			Timer.OneShot(ticks);
			}
		else
			Stop();
		}
	LastError = r;
	Kern::MutexSignal(*Lock);
	NKern::ThreadLeaveCS();
	return r;
	}

static TA64DevState Status(TDes8& aDetail)
	{
	A64Device_Format(aDetail, "PMI8998 LRA %s, error %d", Running ? "running" : Ready ? "ready" : "not probed", LastError);
	return LastError ? EA64DevError : Running || Ready ? EA64DevOk : EA64DevOff;
	}
A64_DEVICE("haptic", "Vibration", "pmi8998_haptics", Status);

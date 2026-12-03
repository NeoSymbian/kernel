// SPDX-License-Identifier: Apache-2.0
//
// fajita_audio.cpp -- the OnePlus 6T's call audio (docs fajita.md OP12d): the WCD9340 codec on SLIMbus
// (qcom_slim_ngd.cpp). A64Audio_Control is the HAL Audio the user side drives (AUDIOD, after the ADSP's SLIMBUS_0
// ports run): the earpiece on the codec's RX0 (port 16, channel 144) -> RX INT0 -> class-H -> EAR PA, the handset mic
// AMIC4 (MIC BIAS1, 2.7 V) -> ADC4 -> DEC7 -> TX7 (port 7, channel 135). 48 kHz 16-bit mono both ways.
// Register facts from Linux sound/soc/codecs/wcd934x.c, wcd-clsh-v2.c, drivers/mfd/wcd934x.c and the postmarketOS
// fajita UCM (which AMIC is the handset mic), read, not copied; private/fajita/op12/op12d-spec.md lists them.
// shortcut: the earpiece only (routes 1/2 = the loudspeaker come with OP12e); no headset detection (OP14).
#include <kernel/kern_priv.h>
#include "board.h"
#include "a64_mutex.h"
#include "a64_device.h"
#include "qcom_slim_ngd.h"

const TUint8 KRxPort = 16, KRxCh = 144, KTxPort = 7, KTxCh = 128 + 7;

static DMutex* Lock;
static NFastMutex LockInit;
static TBool BroughtUp, Running;
static TInt Volume = 7, LastError;								// 0..10
static TBool Muted;

static void Us(TInt aUs) { Kern::NanoWait((TUint32)aUs * 1000); }
static void Ms(TInt aMs) { NKern::Sleep(Max(1, NKern::TimerTicks(aMs))); }

// one register, or a field of it (read-modify-write); the first error sticks
static TInt Err;
static void W(TUint16 aReg, TUint8 aValue)
	{
	if (Err == KErrNone)
		Err = Wcd_Write(aReg, aValue);
	}
static void U(TUint16 aReg, TUint8 aMask, TUint8 aValue)
	{
	if (Err != KErrNone)
		return;
	TUint8 v = 0;
	if ((Err = Wcd_Read(aReg, v)) == KErrNone)
		Err = Wcd_Write(aReg, (TUint8)((v & ~aMask) | (aValue & aMask)));
	}
static void IfW(TUint16 aReg, TUint8 aValue)
	{
	if (Err == KErrNone)
		Err = Wcd_IfWrite(aReg, aValue);
	}

// the earpiece's digital gain: volume 10 = 0 dB, 2 dB a step down (signed dB, 0xff = -1 dB)
static TUint8 RxGain() { return (TUint8)(TInt8)(-2 * (10 - Volume)); }

static void BringUp()											// once after the codec enumerated (MFD + probe)
	{
	W(0x0009, 0x01);											// CODEC_RPM_RST_CTL
	W(0x071b, 0x19);											// SIDO VOUT_A / VOUT_D start-up
	W(0x071c, 0x15);
	Us(1000);
	W(0x0011, 0x05);											// CODEC_RPM_PWR_CDC_DIG_HM_CTL
	W(0x0011, 0x07);
	W(0x0009, 0x03);
	W(0x0009, 0x07);
	W(0x0011, 0x03);
	U(0x0003, 0x03, 0x01);										// MCLK_CFG: 9.6 MHz
	U(0x021b, 0x80, 0x00);										// the DMICs out of reset
	U(0x0622, 0x3f, 0x22);										// MIC BIAS1 2.7 V (DTB), still off
	}

static void ClockOn()											// the codec's clocks from the 9.6 MHz MCLK
	{
	U(0x0601, 0x80, 0x80);										// ANA_BIAS on, precharge
	U(0x0601, 0x40, 0x40);
	Us(1000);
	U(0x0601, 0x40, 0x00);
	U(0x0601, 0x20, 0x00);
	U(0x0711, 0x80, 0x80);										// CLK_SYS_MCLK_PRG: external buffer, /2, external, on
	U(0x0711, 0x30, 0x10);
	U(0x0711, 0x02, 0x00);
	U(0x0711, 0x01, 0x01);
	U(0x0d42, 0x01, 0x01);										// FS counter, digital core clock
	U(0x0d41, 0x01, 0x01);
	U(0x0002, 0x03, 0x00);										// ungate
	Us(10);
	U(0x0603, 0x80, 0x80);										// the RCO bandgap
	Us(100);
	}

static void ClockOff()
	{
	U(0x0711, 0x81, 0x00);
	U(0x0601, 0x80, 0x00);
	U(0x0601, 0x40, 0x00);
	}

static void Routes()											// the mux selections (the UCM's, set every start)
	{
	U(0x0d01, 0x0f, 0x05);										// RX INT0 input 0 = SLIM RX0
	U(0x0b49, 0x01, 0x01);										// INT0 DEM = class-H DSM out
	U(0x0b42, 0x08, 0x08);										// look-ahead delay
	U(0x0b41, 0x0f, 0x04);										// INT0 48 kHz
	U(0x060a, 0x70, 0x40);										// EAR PA gain 0 dB
	U(0x0727, 0x80, 0x00);										// AMIC4 (not 5) into ADC4
	U(0x0d25, 0x0c, 0x04);										// ADC MUX7 = AMIC
	U(0x0aa2, 0x80, 0x00);										// DEC7 from the ADC, not a DMIC
	U(0x0d29, 0x07, 0x04);										// AMIC MUX7 = ADC4
	U(0x0d3b, 0xc0, 0x80);										// SLIM TX7 = DEC7
	U(0x0611, 0x1f, 0x10);										// ADC4 gain (the UCM's 16)
	W(0x0aa4, 0x00);											// DEC7 0 dB
	U(0x0aa1, 0x0f, 0x04);										// DEC7 48 kHz
	U(0x0aa2, 0x06, 0x00);
	// the interface device: RX0 = port 16, TX7 = port 7 (multi-channel bit, watermark 12 bytes + enable)
	IfW(0x180, 0x01);
	IfW(0x040, 0x05);
	IfW(0x11c, 0x80);
	IfW(0x11d, 0x00);
	IfW(0x057, 0x05);
	}

static void EarOn()
	{
	U(0x0608, 0x01, 0x01);										// RX_BIAS
	U(0x0b41, 0x20, 0x20);										// INT0 clock
	U(0x0b53, 0x01, 0x01);										// DSM/DEM clock
	W(0x0b45, RxGain());										// the gain latches once the path clock runs
	U(0x073a, 0x02, 0x00);										// autochop off
	U(0x0c01, 0x01, 0x01);										// class-H: CRC clock, INT0 class-H, flyback, buck
	U(0x0b42, 0x40, 0x40);
	U(0x0608, 0x0c, 0x00);
	U(0x0608, 0x40, 0x40);
	Us(600);
	U(0x06c7, 0x0f, 0x0a);
	Us(100);
	U(0x0608, 0x80, 0x80);
	Us(500);
	U(0x060a, 0x80, 0x80);										// EAR PA
	Ms(5);
	U(0x0b41, 0x10, 0x00);										// unmute
	}

static void EarOff()
	{
	U(0x0b41, 0x10, 0x10);
	U(0x060a, 0x80, 0x00);
	U(0x0b42, 0x40, 0x00);
	U(0x0c01, 0x01, 0x00);
	U(0x0608, 0x80, 0x00);
	Us(500);
	U(0x0608, 0x40, 0x00);
	Us(600);
	U(0x0b41, 0x20, 0x00);
	U(0x0b41, 0x40, 0x40);										// path reset pulse
	U(0x0b41, 0x40, 0x00);
	U(0x0b53, 0x01, 0x00);
	U(0x0608, 0x01, 0x00);
	}

static void MicOn()
	{
	U(0x0622, 0xc0, 0x40);										// MIC BIAS1 on
	Ms(1);
	U(0x0aa1, 0x20, 0x20);										// DEC7 on, high-pass 150 Hz, its reset pulsed
	U(0x0aa2, 0x60, 0x40);
	U(0x0aa9, 0x02, 0x02);
	Ms(1);
	U(0x0aa9, 0x02, 0x00);
	W(0x0aa4, 0x00);											// the gain latches once the decimator runs
	U(0x0611, 0x20, 0x20);										// ADC4: hold, on, then released (downstream)
	U(0x0611, 0x80, 0x80);
	Ms(100);
	U(0x0611, 0x20, 0x00);
	U(0x0aa1, 0x10, Muted ? 0x10 : 0x00);
	}

static void MicOff()
	{
	U(0x0611, 0x80, 0x00);
	U(0x0aa1, 0x20, 0x00);
	U(0x0aa1, 0x10, 0x00);
	U(0x0aa2, 0x06, 0x00);
	U(0x0622, 0xc0, 0x00);
	}

static TInt CodecOn()
	{
	Err = KErrNone;
	if ((Err = Slim_Ensure()) != KErrNone)					// the codec's bus, the first time
		return Err;
	if (!BroughtUp)
		{
		BringUp();
		BroughtUp = Err == KErrNone;
		Kern::Printf("[audio] codec bring-up -> %d", Err);
		}
	ClockOn();
	Kern::Printf("[audio] codec clocks -> %d", Err);
	Routes();
	Kern::Printf("[audio] codec routes -> %d", Err);
	EarOn();
	Kern::Printf("[audio] earpiece path -> %d", Err);
	MicOn();
	Kern::Printf("[audio] mic path -> %d", Err);
	return Err;
	}

static TInt Start()
	{
	if (CodecOn() != KErrNone)
		return Err;
	// the ADSP's SLIMBUS_0 ports already run (AUDIOD starts them first): the codec's side of the channels
	TInt r = Slim_Channel(ETrue, KRxPort, KRxCh, ETrue);
	if (r == KErrNone)
		r = Slim_Channel(ETrue, KTxPort, KTxCh, EFalse);
	Running = r == KErrNone;
	Kern::Printf("[audio] 6T earpiece + handset mic on -> %d (volume %d%s)", r, Volume, Muted ? ", muted" : "");
	return r;
	}

static void CodecOff();
static TInt Stop()
	{
	if (!Running)
		return KErrNone;
	Running = EFalse;
	TInt r = Slim_Channel(EFalse, KTxPort, KTxCh, EFalse);
	TInt r2 = Slim_Channel(EFalse, KRxPort, KRxCh, ETrue);
	Err = KErrNone;
	CodecOff();
	Kern::Printf("[audio] 6T codec off -> %d %d %d", r, r2, Err);
	return Err;
	}

static void CodecOff()
	{
	MicOff();
	EarOff();
	ClockOff();
	}

// ops: 0 probe (2 = this board: the codec is on SLIMbus), 1 start(route), 2 stop, 3 route, 4 volume 0..10, 5 mute;
// 6 mic select, 7 amp faults, 8 jack: nothing to do here (0)
TInt A64Audio_Control(TInt aOp, TInt aArg)
	{
	TInt r = A64Mutex_Init(Lock, LockInit, _L("Audio6T"), KMutexOrdGeneral4);
	if (r != KErrNone)
		return r;
	NKern::ThreadEnterCS();
	Kern::MutexWait(*Lock);
	switch (aOp)
		{
	case 0:
		r = 2;
		break;
	case 1:
		if (Running)
			Stop();
		r = Start();
		if (r != KErrNone)
			Stop();
		break;
	case 2:
		r = Stop();
		break;
	case 4:
		if (aArg < 0 || aArg > 10)
			{
			r = KErrArgument;
			break;
			}
		Volume = aArg;
		r = Running ? Wcd_Write(0x0b45, RxGain()) : KErrNone;
		break;
	case 5:
		Muted = aArg != 0;
		Err = KErrNone;
		if (Running)
			U(0x0aa1, 0x10, Muted ? 0x10 : 0x00);
		r = Err;
		break;
	case 20:												// debug (the monitor's "audio op"): the codec's paths only, no channels
		r = CodecOn();
		break;
	case 21:
		Err = KErrNone;
		CodecOff();
		r = Err;
		break;
	case 3:
	case 6:
	case 7:
	case 8:
		r = KErrNone;
		break;
	default:
		r = KErrNotSupported;
		}
	LastError = r < 0 ? r : KErrNone;
	Kern::MutexSignal(*Lock);
	NKern::ThreadLeaveCS();
	return r;
	}

void A64Audio_Report(void (*aSay)(const char*, ...))
	{
	aSay("audio: 6T WCD9340 %s, volume %d%s, last error %d", Running ? "on (earpiece + AMIC4)" : "off", Volume,
		Muted ? ", muted" : "", LastError);
	}

static TA64DevState Status(TDes8& aDetail)
	{
	A64Device_Format(aDetail, "WCD9340 earpiece + mic %s, error %d", Running ? "on" : "off", LastError);
	return LastError ? EA64DevError : Running ? EA64DevOk : EA64DevOff;
	}
A64_DEVICE("audio", "Call audio", "fajita_audio", Status);

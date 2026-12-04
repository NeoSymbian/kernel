// SPDX-License-Identifier: Apache-2.0
//
// fajita_audio.cpp -- the OnePlus 6T's call audio (docs fajita.md OP12d): the WCD9340 codec on SLIMbus
// (qcom_slim_ngd.cpp). A64Audio_Control is the HAL Audio the user side drives (AUDIOD, after the ADSP's SLIMBUS_0
// ports run): the earpiece on the codec's RX0 (port 16, channel 144) -> RX INT0 -> class-H -> EAR PA, the handset mic
// AMIC4 (MIC BIAS1, 2.7 V) -> ADC4 -> DEC7 -> TX7 (port 7, channel 135). 48 kHz 16-bit mono both ways.
// Register facts from Linux sound/soc/codecs/wcd934x.c, wcd-clsh-v2.c, drivers/mfd/wcd934x.c and the postmarketOS
// fajita UCM (which AMIC is the handset mic), read, not copied; private/fajita/op12/op12d-spec.md lists them.
// OP12e: the loudspeaker, an NXP TFA9894 at 0x34 on QUP wrapper 0 SE4 (gpio89/90), reset gpio69, fed by the ADSP's
// quaternary MI2S (SD1, 1.536 MHz bit clock, the ADSP the master). No calibration: its protection DSP stays bypassed
// (OnePlus's own container profile "dsp_bypass_P": CFE 0, AMPC 0, AMPINSEL 0 = the I2S input straight to the amp,
// DCINSEL 0, HPFBYP 1), the boost a follower (DCA 0: the output never swings above the battery), the input at -6 dB
// (INPLEV 1), OnePlus's gain step 4 (TDMSPKG). AUDIOD scales its PCM to -20 dBFS at most (the owner's cap). Register
// facts from OnePlus's tfa98xx driver (tfa_init.c tfa9894 patches), the container's fields and the TFA9894 datasheet,
// read, not copied (private/fajita/op12/op12e-spec.md).
// Routes (AUDIOD's 6T form): bit 0 the loudspeaker (else the earpiece), bit 8 the mic's path too.
// shortcut: no headset detection (OP14); no speaker protection or calibration.
#include <kernel/kern_priv.h>
#include "board.h"
#include "a64_mutex.h"
#include "a64_device.h"
#include "qcom_slim_ngd.h"
#include "qcom_geni_i2c.h"

const TUint8 KRxPort = 16, KRxCh = 144, KTxPort = 7, KTxCh = 128 + 7;

static DMutex* Lock;
static NFastMutex LockInit;
static TBool BroughtUp, Running, EarRun, MicRun, SpkRun;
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

static TBool CodecUp;
static TInt CodecOn(TBool aEar = ETrue, TBool aMic = ETrue)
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
	if (aEar)
		{
		EarOn();
		Kern::Printf("[audio] earpiece path -> %d", Err);
		}
	if (aMic)
		{
		MicOn();
		Kern::Printf("[audio] mic path -> %d", Err);
		}
	CodecUp = ETrue;
	return Err;
	}

// ---- the loudspeaker: the TFA9894 (OP12e)
const TInt KAmpEngine = 2;									// qcom_geni_i2c.cpp: QUP wrapper 0 SE4
const unsigned long KSe4 = 0x00890000;
const TUint KAmp = 0x34;
const TUint32 KGcc = 0x00100000, KTlmm = 0x03400000, KNorth = 0x500000, KSouth = 0x900000, KEast = 0x100000;
static volatile TUint32& Mmio(TUint32 aPhys) { return *(volatile TUint32*)A64_Io(aPhys); }
static volatile TUint32& PinCtl(TUint32 aTile, TInt aGpio) { return Mmio(KTlmm + aTile + 0x1000 * aGpio); }
static TBool AmpReady;
static TUint16 AmpRev;

static TInt AmpR(TUint8 aReg, TUint16& aV)
	{
	TUint8 b[2];
	TInt r = I2c_Xfer(KAmpEngine, KAmp, &aReg, 1, b, 2);
	aV = (TUint16)(b[0] << 8 | b[1]);							// big-endian
	return r;
	}
static void AmpW(TUint8 aReg, TUint16 aV)
	{
	TUint8 b[3] = { aReg, (TUint8)(aV >> 8), (TUint8)aV };
	if (Err == KErrNone)
		Err = I2c_Xfer(KAmpEngine, KAmp, b, 3, NULL, 0);
	}
static void AmpF(TUint8 aReg, TInt aLsb, TInt aWidth, TUint aValue)	// one bitfield
	{
	TUint16 v = 0;
	if (Err == KErrNone)
		Err = AmpR(aReg, v);
	TUint16 m = (TUint16)(((1u << aWidth) - 1) << aLsb);
	AmpW(aReg, (TUint16)((v & ~m) | ((aValue << aLsb) & m)));
	}

// once: the bus's clocks and pins, the amp's reset pulsed, its revision read
static TInt AmpProbe()
	{
	if (AmpReady)
		return KErrNone;
	Mmio(KGcc + 0x5200c) |= (1u << 6) | (1u << 7) | (1u << 8) | (1u << 9) | (1u << 14);	// wrap0 AHB, core, SE4
	for (TInt t = 0; t < 100 && (Mmio(KGcc + 0x117004) | Mmio(KGcc + 0x117008) | Mmio(KGcc + 0x1174f0)) >> 31; ++t)
		Us(10);
	Mmio(KGcc + 0x1174f8) = 1;									// SE4's RCG: XO / 1
	Mmio(KGcc + 0x1174f4) |= 1;
	for (TInt t = 0; t < 100 && (Mmio(KGcc + 0x1174f4) & 1); ++t)
		Us(10);
	PinCtl(KSouth, 89) = 2 << 2;								// qup4: function 2 on gpio89, 3 on gpio90; 2 mA
	PinCtl(KSouth, 90) = 3 << 2;
	TInt r = I2c_Open(KAmpEngine, KSe4, 400);
	if (r != 3)
		{
		Kern::Printf("[audio] amp I2C (QUP0 SE4) -> %d: cbcr %x %x %x", r, Mmio(KGcc + 0x117004), Mmio(KGcc + 0x117008),
			Mmio(KGcc + 0x1174f0));
		return r < 0 ? r : KErrNotSupported;
		}
	volatile TUint32& io = *(volatile TUint32*)A64_Io(KTlmm + KEast + 0x1000 * 69 + 4);
	PinCtl(KEast, 69) = 0x200;									// gpio69 out: the reset, high for 1 ms
	io = 2;
	Ms(1);
	io = 0;
	Ms(1);
	if ((r = AmpR(0x03, AmpRev)) != KErrNone || (AmpRev & 0xff) != 0x94)
		{
		Kern::Printf("[audio] TFA9894 revision read -> %d (%04x)", r, AmpRev);
		return r != KErrNone ? r : KErrNotSupported;
		}
	Kern::Printf("[audio] TFA9894 revision %04x", AmpRev);
	AmpReady = ETrue;
	return KErrNone;
	}

// the amp on, after the ADSP's QUAT MI2S port started (its bit clock is the amp's PLL reference)
static TInt SpkOn()
	{
	Err = AmpProbe();
	if (Err != KErrNone)
		return Err;
	for (TInt g = 58; g <= 61; ++g)
		PinCtl(KNorth, g) = 0x0c4;								// qua_mi2s (function 1), 8 mA: SCK, WS, SD0, SD1
	AmpW(0x00, 0x0002);											// I2CR: the registers to their defaults
	Ms(1);
	AmpF(0x90, 0, 1, 1);										// the protection DSP held in reset
	TUint16 key = 0;
	AmpW(0x0f, 0x5a6b);											// the hidden registers open for the patch
	if (Err == KErrNone)
		Err = AmpR(0xfb, key);
	AmpW(0xa0, key ^ 0x005a);
	static const TUint16 KPatch1a[][2] = { { 0x00, 0xa245 }, { 0x01, 0x15da }, { 0x02, 0x5288 }, { 0x52, 0xbe17 },
		{ 0x53, 0x0dbe }, { 0x56, 0x05c3 }, { 0x57, 0x0344 }, { 0x61, 0x0032 }, { 0x71, 0x00cf }, { 0x72, 0x34a9 },
		{ 0x73, 0x38c8 }, { 0x76, 0x0067 }, { 0x80, 0x0000 }, { 0x81, 0x5799 }, { 0x82, 0x0104 } };
	static const TUint16 KPatch0a[][2] = { { 0x00, 0xa245 }, { 0x02, 0x51e8 }, { 0x52, 0xbe17 }, { 0x57, 0x0344 },
		{ 0x61, 0x0033 }, { 0x71, 0x00cf }, { 0x72, 0x34a9 }, { 0x73, 0x3808 }, { 0x76, 0x0067 }, { 0x80, 0x0000 },
		{ 0x81, 0x5715 }, { 0x82, 0x0104 } };
	static const TUint16 KPatchN2[][2] = { { 0x01, 0x15da }, { 0x02, 0x51e8 }, { 0x04, 0x0200 }, { 0x52, 0xbe17 },
		{ 0x53, 0x0dbe }, { 0x57, 0x0344 }, { 0x61, 0x0032 }, { 0x71, 0x6ecf }, { 0x72, 0xb4a9 }, { 0x73, 0x38c8 },
		{ 0x76, 0x0067 }, { 0x80, 0x0000 }, { 0x81, 0x5799 }, { 0x82, 0x0104 } };
	const TUint16 (*patch)[2] = AmpRev == 0x1a94 ? KPatch1a : AmpRev == 0x0a94 ? KPatch0a : KPatchN2;
	TInt n = AmpRev == 0x1a94 ? sizeof(KPatch1a) / 4 : AmpRev == 0x0a94 ? sizeof(KPatch0a) / 4 : sizeof(KPatchN2) / 4;
	for (TInt i = 0; i < n; ++i)
		AmpW((TUint8)patch[i][0], patch[i][1]);
	AmpF(0x02, 0, 4, 8);										// AUDFS 48 kHz
	// the container's interface fields: 16-bit slots, the speaker on slot 0 (left), its sink gain 4
	AmpF(0x21, 0, 4, 0);										// TDMNBCK
	AmpF(0x22, 0, 5, 15);										// TDMSLLN
	AmpF(0x22, 10, 5, 15);										// TDMSSIZE
	AmpF(0x20, 1, 1, 1);										// TDMSPKE
	AmpF(0x20, 2, 1, 1);										// TDMDCE
	AmpF(0x20, 5, 2, 3);										// TDMCFE, TDMCF2E
	AmpF(0x23, 0, 4, 0);										// TDMSPKS: slot 0
	AmpF(0x23, 4, 4, 1);										// TDMDCS
	AmpF(0x23, 8, 2, 1);										// TDMCFSEL
	AmpF(0x24, 8, 4, 0);										// TDMCFS
	AmpF(0x24, 12, 4, 1);										// TDMCF2S
	AmpF(0x57, 0, 8, 0x44);										// TDMDCG 4, TDMSPKG 4
	AmpF(0x70, 0, 16, 30 | 63 << 6 | 15 << 12);					// boost DCVOF 30, DCVOS 63, DCMCC 15
	AmpF(0x50, 2, 4, 4);										// BSST
	// the bypass profile, a follower boost, the input -6 dB
	AmpF(0x00, 2, 1, 0);										// CFE: the DSP off
	AmpF(0x00, 6, 1, 0);										// AMPC: the DSP doesn't drive the amp
	AmpF(0x00, 4, 1, 0);										// DCA: boost follower
	AmpF(0x00, 13, 1, 1);										// HPFBYP
	AmpF(0x01, 0, 2, 0);										// AMPINSEL: the I2S input
	AmpF(0x57, 8, 2, 0);										// DCINSEL
	AmpF(0x02, 4, 1, 1);										// INPLEV -6 dB
	// power up: the clocks from BCK, then operating, then the amp
	AmpF(0x00, 5, 1, 0);										// SBSL 0
	AmpF(0x01, 2, 1, 1);										// MANSCONF
	AmpF(0x00, 0, 1, 0);										// PWDN 0
	TUint16 st = 0;
	for (TInt t = 0; t < 50 && Err == KErrNone; ++t)
		{
		Err = AmpR(0x10, st);
		if (st & (1u << 6))										// CLKS
			break;
		Ms(1);
		}
	AmpF(0x04, 6, 1, 0);										// MANAOOSC
	AmpF(0x00, 5, 1, 1);										// SBSL: operating
	AmpF(0x00, 3, 1, 1);										// AMPE
	TUint16 s14 = 0, s11 = 0, c20 = 0;
	for (TInt t = 0; t < 50 && Err == KErrNone; ++t)
		{
		Err = AmpR(0x10, st);
		if (st & (1u << 12))									// AMPS
			break;
		Ms(1);
		}
	AmpR(0x14, s14);
	AmpR(0x11, s11);
	AmpR(0x20, c20);
	Kern::Printf("[audio] TFA9894 on -> %d: status %04x %04x state %d, tdm %04x", Err, st, s11, (s14 >> 3) & 0xf, c20);
	if (Err == KErrNone && !(st & (1u << 6)))
		Err = KErrTimedOut;										// no clock from the ADSP's port
	return Err;
	}

static void SpkOff()
	{
	Err = KErrNone;
	AmpF(0x00, 3, 1, 0);										// AMPE off, then wait for the switching to stop
	TUint16 st = 0;
	for (TInt t = 0; t < 10 && Err == KErrNone; ++t)
		{
		Err = AmpR(0x10, st);
		if (!(st & (1u << 11)))
			break;
		Ms(1);
		}
	AmpF(0x00, 0, 1, 1);										// PWDN
	AmpF(0x04, 6, 1, 1);										// MANAOOSC
	}

// aRoute (AUDIOD's 6T form): bit 0 the loudspeaker, else the earpiece; bit 8 the mic too
static TInt Start(TInt aRoute)
	{
	TBool spk = aRoute & 1, mic = aRoute & 0x100;
	TInt r = KErrNone;
	if (!spk || mic)
		{
		if (CodecOn(!spk, mic) != KErrNone)						// the codec's paths and clocks
			return Err;
		// the ADSP's SLIMBUS_0 ports already run (AUDIOD starts them first): the codec's side of the channels
		if (!spk)
			{
			r = Slim_Channel(ETrue, KRxPort, KRxCh, ETrue);
			EarRun = r == KErrNone;
			}
		if (r == KErrNone && mic)
			{
			r = Slim_Channel(ETrue, KTxPort, KTxCh, EFalse);
			MicRun = r == KErrNone;
			}
		}
	if (r == KErrNone && spk)
		{
		r = SpkOn();
		SpkRun = r == KErrNone;
		}
	Running = r == KErrNone;
	Kern::Printf("[audio] 6T %s%s on -> %d (volume %d%s)", spk ? "loudspeaker" : "earpiece", mic ? " + mic" : "", r,
		Volume, Muted ? ", muted" : "");
	return r;
	}

static void CodecOff();
static TInt Stop()
	{
	TInt r = KErrNone, r2 = KErrNone;
	if (SpkRun)
		SpkOff();
	if (MicRun)
		r = Slim_Channel(EFalse, KTxPort, KTxCh, EFalse);
	if (EarRun)
		r2 = Slim_Channel(EFalse, KRxPort, KRxCh, ETrue);
	TBool codec = Running && (EarRun || MicRun || CodecUp);
	Running = SpkRun = MicRun = EarRun = EFalse;
	Err = KErrNone;
	if (codec)
		CodecOff();
	Kern::Printf("[audio] 6T audio off -> %d %d %d", r, r2, Err);
	return Err;
	}

static void CodecOff()
	{
	MicOff();
	EarOff();
	ClockOff();
	CodecUp = EFalse;
	}

// Before every ADSP (re)start (qcom_adsp.cpp): the codec held in reset (gpio64 low) until the first call brings the
// SLIMbus up again. It sits on an always-on 1.8 V rail, so it kept its last session across our warm resets: still
// enumerated and clocked on the bus while a fresh ADSP took it over, and boots then reset the SoC into crash-dump
// mode about 30 s in (2026-12-03/04, every image after the first session that had powered the codec up).
void A64Board_AudioReset()
	{
	volatile TUint32& io = *(volatile TUint32*)A64_Io(0x03940004);
	*(volatile TUint32*)A64_Io(0x03940000) = 0x200;				// gpio64 out, low: reset asserted
	io = 0;
	Slim_Forget();
	BroughtUp = Running = EarRun = MicRun = SpkRun = CodecUp = EFalse;
	Kern::Printf("[audio] WCD9340 held in reset for the ADSP's start");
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
		r = Start(aArg);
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
	aSay("audio: 6T %s%s%s%s, volume %d%s, last error %d; TFA9894 %04x", Running ? "on:" : "off", EarRun ? " earpiece" : "",
		SpkRun ? " loudspeaker" : "", MicRun ? " mic" : "", Volume, Muted ? ", muted" : "", LastError, AmpRev);
	}

static TA64DevState Status(TDes8& aDetail)
	{
	A64Device_Format(aDetail, "WCD9340 earpiece + mic %s, error %d", Running ? "on" : "off", LastError);
	return LastError ? EA64DevError : Running ? EA64DevOk : EA64DevOff;
	}
A64_DEVICE("audio", "Call audio", "fajita_audio", Status);

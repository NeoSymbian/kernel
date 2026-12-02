// SPDX-License-Identifier: Apache-2.0
//
// fajita_battery.cpp -- the OnePlus 6T's battery for the UI (docs fajita.md OP9): the same eight words as the Pixel's
// qcom_battery.cpp (HAL 0x4e1a, qcom_battery.h's layout), from the 6T's own parts:
// - the fuel gauge: a TI bq27xxx at I2C 0x55 on QUP SE10 (0xa88000). OnePlus marks PMI8998's own gauge
//   "oem,use_external_fg" (live DT), so this chip is the real one. bq27541 or bq27411: told apart by DEVICE_TYPE;
// - the charger: PMI8998's SMB2 block at SPMI SID 2, the same registers as the Pixel's PM660 (copied logic).
// The gauge is only read: the one write on its bus is the DEVICE_TYPE control command (a read-type subcommand); never
// sealed/unsealed, no data flash, no other address (the SMB1355 chargers at 0x08/0x0c and the Dash MCU at 0x26 share
// the bus). PMI8998 gets two writes, from ChargerTick below: its charge current and its USB input limit.
#include <kernel/kern_priv.h>
#include "qcom_spmi.h"
#include "qcom_geni_i2c.h"
#include "a64_device.h"
#include "a64_dbgmon.h"

TInt A64BatteryRead(TUint32 aWords[8]);
TInt A64Battery_Hal(TAny* aDescriptor);
void A64BatteryDump();
void ChargerTick();

const TInt KEngine = 1;									// qcom_geni_i2c.cpp: engine 1 = SE10
const unsigned long KSe10 = 0x00a88000;
const unsigned KGauge = 0x55;
const TInt KSid = 2;									// PMI8998
const TInt KPmicType = 0x51, KPmiSubtype = 0x15;		// PMIC type/subtype at 0x0104/0x0105: PMI8998, read on the 6T

// the gauge's standard commands, per chip: temperature (0.1 K), voltage (mV), flags, average current (mA, signed),
// state of charge (%)
struct TGaugeMap { TUint16 iType; const char* iName; TUint8 iTemp, iVolt, iFlags, iCurrent, iSoc; };
static const TGaugeMap Maps[] = {
	{ 0x0541, "bq27541", 0x06, 0x08, 0x0a, 0x14, 0x2c },
	{ 0x0421, "bq27411", 0x02, 0x04, 0x06, 0x10, 0x1c } };
static const TGaugeMap* Map;							// NULL: not found (yet)
static TInt Opened = KErrNotReady;						// I2c_Open's answer: 3 = an I2C engine
static TInt DeviceType = -1;
// shortcut: no lock around the first open/identify; two threads racing it only repeat the same reads

// one 16-bit little-endian command of the gauge: the only reads on the bus
static TInt Word(TUint8 aCmd)
	{
	if (!Map || (aCmd != Map->iTemp && aCmd != Map->iVolt && aCmd != Map->iFlags && aCmd != Map->iCurrent &&
		aCmd != Map->iSoc))
		return KErrAccessDenied;
	TUint8 v[2];
	TInt r = I2c_Xfer(KEngine, KGauge, &aCmd, 1, v, 2);
	return r != KErrNone ? r : v[0] | v[1] << 8;
	}

static void Identify()
	{
	if (Map || DeviceType >= 0)
		return;
	if (Opened != 3)
		Opened = I2c_Open(KEngine, KSe10, 100);
	if (Opened != 3)
		return;
	static const TUint8 deviceType[3] = { 0x00, 0x01, 0x00 };	// CONTROL = DEVICE_TYPE (0x0001)
	const TUint8 control = 0x00;
	TUint8 v[2];
	TInt r = I2c_Xfer(KEngine, KGauge, deviceType, 3, NULL, 0);
	Kern::NanoWait(200000);								// the gauge needs ~66 us between a command and its answer
	if (r == KErrNone)
		r = I2c_Xfer(KEngine, KGauge, &control, 1, v, 2);
	DeviceType = r == KErrNone ? (v[0] | v[1] << 8) : r;
	for (TUint i = 0; i < sizeof(Maps) / sizeof(Maps[0]); ++i)
		if (DeviceType == Maps[i].iType)
			Map = &Maps[i];
	}

static TInt Byte(TUint32 aAddress) { return Spmi_Read(KSid, aAddress); }

TInt A64BatteryRead(TUint32 a[8])
	{
	for (TInt i = 0; i < 8; ++i) a[i] = 0;
	a[0] = 1;
	Identify();
	TInt mv = Word(Map ? Map->iVolt : 0), soc = Word(Map ? Map->iSoc : 0);
	if (mv >= 0)
		{
		a[1] |= 1;
		a[2] = mv >= 2500 && mv <= 4600;				// a sane cell voltage: a battery is there
		if (a[2])
			{
			a[1] |= 4;
			a[4] = (TUint32)mv * 1000;
			}
		}
	if (a[2] && soc >= 0 && soc <= 100)
		{
		a[1] |= 2;
		a[3] = soc;
		}
	// the charger (PMI8998, the Pixel's logic): status bits read twice, so an attach edge can't mix with old state
	if (Spmi_Version() >= 0 && Byte(0x0104) == KPmicType && Byte(0x0105) == KPmiSubtype)
		for (TInt tries = 0; tries < 5; ++tries)
			{
			TInt usb = Byte(0x1310), path = Byte(0x160b), phase = Byte(0x1006), faults = Byte(0x1007);
			if (usb < 0 || path < 0 || phase < 0 || faults < 0)
				{
				if (usb >= 0) { a[1] |= 8; a[5] = !!(usb & 0x10); }
				break;
				}
			TInt u2 = Byte(0x1310), p2 = Byte(0x160b), s2 = Byte(0x1006), f2 = Byte(0x1007);
			if (u2 < 0 || p2 < 0 || s2 < 0 || f2 < 0) break;
			if (((usb ^ u2) & 0x10) || ((path ^ p2) & 0x11) || ((phase ^ s2) & 7) || ((faults ^ f2) & 0x20))
				continue;
			a[1] |= 8 | 16;
			a[5] = !!(usb & 0x10);
			a[6] = (path & 0x11) == 0x11;
			if (a[1] & 1)								// no charging/full claim without knowing the battery is there
				{
				a[1] |= 32;
				a[7] = !a[2] ? 3 : !a[6] ? 1 : (faults & 0x20) ? 3 : (phase & 7) <= 4 ? 2 : (phase & 7) <= 6 ? 4 : 3;
				}
			break;
			}
	return a[1] ? KErrNone : KErrNotReady;
	}

// The charger (owner, 2026-12-02: make it charge, conservatively). ABL leaves PMI8998 charging on (its enable pin)
// but its fast-charge current at 0 mA, so the battery never charges. ChargerTick (every 10 s, fajita_charger.cpp)
// sets 1 A (Linux's qcom_pmi8998_charger.c caps the OnePlus 6/6T at 1 A too) while the gauge reads 2..43 C, back to
// 0 at <= 0 or >= 45 C (the DT's warm limit) or when the gauge can't be read; and the USB input limit from the port
// type. The float voltage (ABL's 4.3425 V), the enable pin, recharge and the watchdog stay ABL's.
// shortcut: no step charging or software full detection (OnePlus's op,sw-* in the DT): the hardware terminates;
// 1 A / 4.34 V sit well inside the DT's 1950 mA / 4.40 V.
const TUint32 KFcc = 0x1061, KIcl = 0x1370, KApsdDone = 0x1307, KApsd = 0x1308;
const TInt KFccOn = 1000 / 25, KIclSdp = 500 / 25, KIclHigh = 1500 / 25;	// 25 mA per step
static const char* ChargeWhy = "not started";

// may the battery charge at aDeciC (0.1 C)? aWasOn: it is charging now (2 C of hysteresis around the limits)
TBool ChargeAllowed(TBool aGaugeOk, TInt aDeciC, TBool aWasOn)
	{
	if (!aGaugeOk)
		return EFalse;
	return aWasOn ? aDeciC > 0 && aDeciC < 450 : aDeciC >= 20 && aDeciC <= 430;
	}

// the input limit for an APSD result: a charging port (CDP, bit 2) or a charger (DCP, bit 3) 1.5 A, else 500 mA
TInt IclFor(TInt aApsd) { return aApsd >= 0 && (aApsd & 0x0c) ? KIclHigh : KIclSdp; }

void ChargerTick()
	{
	if (Spmi_Version() < 0 || Byte(0x0104) != KPmicType || Byte(0x0105) != KPmiSubtype)
		return;											// not the charger we know: nothing is written
	Identify();
	TInt t = Word(Map ? Map->iTemp : 0), mv = Word(Map ? Map->iVolt : 0), fcc = Byte(KFcc);
	if (fcc < 0)
		return;
	const TBool ok = Map && t >= 0 && mv >= 2500 && mv <= 4600;
	const TInt deci = ok ? t - 2731 : 0;
	const TBool on = ChargeAllowed(ok, deci, fcc == KFccOn);
	ChargeWhy = on ? "charging allowed" : !ok ? "blocked: no gauge reading" : deci < 225 ? "blocked: cold" :
		"blocked: hot";
	const TInt want = on ? KFccOn : 0;
	if (fcc != want)
		Kern::Printf("[charger] current %d -> %d mA (%s, %d.%d C): %d", fcc * 25, want * 25, ChargeWhy, deci / 10,
			(deci < 0 ? -deci : deci) % 10, Spmi_Write(KSid, KFcc, want));
	const TInt done = Byte(KApsdDone);
	if ((Byte(0x1310) & 0x10) && done > 0 && (done & 1))
		{
		const TInt apsd = Byte(KApsd), icl = IclFor(apsd), cur = Byte(KIcl);
		if (cur >= 0 && cur != icl)
			Kern::Printf("[charger] USB input limit %d -> %d mA (APSD 0x%x): %d", cur * 25, icl * 25, apsd,
				Spmi_Write(KSid, KIcl, icl));
		}
	}

TInt A64Battery_Hal(TAny* aDescriptor)
	{
	TUint32 words[8];
	TInt r = A64BatteryRead(words);
	if (r != KErrNone) return r;
	TBuf8<32> out;
	for (TInt i = 0; i < 8; ++i)
		for (TInt b = 0; b < 4; ++b)
			out.Append((TUint8)(words[i] >> (8 * b)));
	return Kern::ThreadDesWrite(&Kern::CurrentThread(), aDescriptor, out, 0, KChunkShiftBy0, NULL);
	}

void A64BatteryDump()
	{
	TUint32 a[8];
	TInt r = A64BatteryRead(a);
	A64Mon_Say("battery read %d; valid 0x%x; present %u; %u%%; %u uV; USB present %u online %u; state %u "
		"(1 discharge, 2 charge, 3 idle, 4 full)", r, a[1], a[2], a[3], a[4], a[5], a[6], a[7]);
	A64Mon_Say("battery gauge: SE10 open %d, 0x%02x device type 0x%x (%s)", Opened, KGauge, DeviceType,
		Map ? Map->iName : "unknown");
	if (Map)
		{
		TInt t = Word(Map->iTemp), i = Word(Map->iCurrent);
		A64Mon_Say("battery gauge: %d mV, %d mA (avg), %d.%d C, flags 0x%x, SOC %d%%", Word(Map->iVolt),
			i >= 0 ? (TInt)(TInt16)i : i, t >= 0 ? (t - 2731) / 10 : t, t >= 0 ? (t - 2731) % 10 : 0,
			Word(Map->iFlags), Word(Map->iSoc));
		}
	if (Spmi_Version() >= 0)
		{
		// PMI8998's own (unprofiled) gauge: its battery voltage as a cross-check, 122.07 uV per bit
		TInt lo = Byte(0x41a0), hi = Byte(0x41a1);
		A64Mon_Say("battery PMI8998: type 0x%x subtype 0x%x; FG voltage %d mV; charger phase 0x%x faults 0x%x usb 0x%x "
			"path 0x%x", Byte(0x0104), Byte(0x0105), lo >= 0 && hi >= 0 ? (TInt)((TUint64)(lo | hi << 8) * 122070 /
			1000000) : -1, Byte(0x1006), Byte(0x1007), Byte(0x1310), Byte(0x160b));
		// WD_CFG b0/b1 = watchdog on / on plug-in (left off: nothing pets it)
		A64Mon_Say("battery charger watchdog: cfg 0x%x timeouts 0x%x status 0x%x; CHGR_CFG2 0x%x", Byte(0x1651),
			Byte(0x1653), Byte(0x160c), Byte(0x1051));
		A64Mon_Say("battery charger: %s; current %d mA, USB input limit %d mA (in force %d mA), APSD 0x%x, float "
			"0x%x", ChargeWhy, Byte(KFcc) * 25, Byte(KIcl) * 25, Byte(0x1607) * 25, Byte(KApsd), Byte(0x1070));
		}
	}

static TA64DevState BatteryStatus(TDes8& aDetail)
	{
	TUint32 a[8];
	TInt r = A64BatteryRead(a);
	if (r != KErrNone)
		{
		A64Device_Format(aDetail, "unavailable (%d)", r);
		return r == KErrNotReady ? EA64DevOff : EA64DevError;
		}
	A64Device_Format(aDetail, "%s; valid=0x%x; ", Map ? Map->iName : "no gauge", a[1]);
	if (a[1] & 2) A64Device_Format(aDetail, "%u%%; ", a[3]);
	if (a[1] & 4) A64Device_Format(aDetail, "%u uV; ", a[4]);
	A64Device_Format(aDetail, "%s", ChargeWhy);
	return EA64DevPartial;
	}
A64_DEVICE("battery", "Battery and charger (bq27xxx, PMI8998)", "fajita_battery", BatteryStatus);

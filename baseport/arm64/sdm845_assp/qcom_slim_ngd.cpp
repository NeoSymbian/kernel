// SPDX-License-Identifier: Apache-2.0
//
// qcom_slim_ngd.cpp -- the apps processor's side of the SDM845 audio SLIMbus (docs fajita.md OP12c): the ADSP masters
// the bus; our controller, the NGD (non-ported generic device, DTB slim@171c0000 "qcom,slim-ngd", cell-index 1), is
// its satellite. HWHUB first has the ADSP select the instance and power the bus (QMI 0x301, neohw hub/slim.rs), then
// HAL SlimStart runs this on its own thread:
//   1. the WCD9340's master clock (RPMh LN_BB_CLK2, 9.6 MHz) on, its reset (GPIO 64) pulsed: it then enumerates;
//   2. the NGD enabled in register mode (no BAM: messages through its TX/RX registers, polled);
//   3. the ADSP's MASTER_CAPABILITY answered with REPORT_SATELLITE; the NGD gets its logical address;
//   4. the codec's two devices (PGD: registers, IFD: ports) looked up by enumeration address (ADDR_QUERY);
//   5. the codec's chip ID read through value elements on the PGD (16-bit registers, paged through 0x800).
// Facts from Linux drivers/slimbus (qcom-ngd-ctrl.c, messaging.c), drivers/mfd/wcd934x.c and OnePlus's downstream
// slim-msm-ngd.c (register mode), read, not copied; private/fajita/op12/op12c-spec.md lists them.
#include <kernel/kern_priv.h>
#include "board.h"
#include "a64_device.h"
#include "a64_mutex.h"
#include "qcom_rpmh.h"
#include "qcom_slim_ngd.h"

const TUint32 KSlim = 0x171c0000;						// the controller block; the NGD at +0x1000 (v2, odd index)
const TUint32 KWcdReset = 0x03940000;					// TLMM north, gpio64: the codec's reset (cfg; io at +4)
enum { ECfg = 0x0, EStatus = 0x4, ERxMsgqCfg = 0x8, EIntEn = 0x10, EIntStat = 0x14, EIntClr = 0x18, ETxMsg = 0x30,
	ERxMsg = 0x70 };
const TUint32 KIntRecfg = 1u << 24, KIntNack = 1u << 25, KIntBufConte = 1u << 26, KIntTxInval = 1u << 27,
	KIntIeVe = 1u << 28, KIntDevErr = 1u << 29, KIntRx = 1u << 30, KIntTxSent = 1u << 31;
const TUint32 KIntErrors = KIntNack | KIntBufConte | KIntTxInval | KIntDevErr;
const TUint8 KMtCore = 0, KMtDestUser = 2, KMtSrcUser = 6, KLaMgr = 0xff;
const TUint8 KMcMasterCap = 0x0, KMcReportSat = 0x1, KMcAddrQuery = 0xd, KMcAddrReply = 0xe, KMcAck = 0x25,
	KMcReqValue = 0x60, KMcReplyValue = 0x64, KMcChangeValue = 0x68;
// the satellite's channel messages (OP12d; Linux qcom-ngd-ctrl.c / OnePlus slim-msm-ngd.c facts)
const TUint8 KMcDefActChan = 0x21, KMcChanCtrl = 0x23, KMcReconfigNow = 0x24, KMcConnectSrc = 0x2c,
	KMcConnectSink = 0x2d, KMcDisconnect = 0x2e;
// the WCD9340's enumeration addresses (DTB tavil_codec elemental-addr / qcom,cdc-slim-ifd-elemental-addr)
static const TUint8 KEa[2][6] = { { 0x00, 0x01, 0x50, 0x02, 0x17, 0x02 }, { 0x00, 0x00, 0x50, 0x02, 0x17, 0x02 } };

static TUint32 NgdOff;
static TInt Step, Error;
static TUint32 Ver;
static TUint8 La[2] = { 0xff, 0xff };					// PGD, IFD
static TUint8 Tid, Page = 0xff;
static TUint16 ChipMinor, ChipMajor;
static TUint32 RxSeen, LastStat;
static TDynamicDfcQue* Queue;
static volatile TBool Running;
static DMutex* Lock;											// one transaction on the NGD at a time
static NFastMutex LockInit;
static TUint8 DefActClient = 0x0f;								// DEF_ACT_CHAN's client byte (0xcf if refused)

static volatile TUint32& Reg(TUint32 aOff) { return *(volatile TUint32*)A64_Io(KSlim + NgdOff + aOff); }
static void SleepMs(TInt aMs) { NKern::Sleep(Max(1, NKern::TimerTicks(aMs))); }
static TInt Fail(TInt aErr, const char* aWhat)
	{
	Error = aErr;
	Kern::Printf("[slim] step %d: %s failed (%d); status %x int %x", Step, aWhat, aErr, Reg(EStatus), Reg(EIntStat));
	return aErr;
	}

// one message: header {len, mt, mc, dt 0 = logical address, la}, then aLen payload bytes
static TInt Send(TUint8 aMt, TUint8 aMc, TUint8 aLa, const TUint8* aPayload, TInt aLen)
	{
	TUint32 w[10];
	TInt len = 3 + aLen;
	if (len > 31)
		return KErrArgument;
	memclr(w, sizeof(w));
	w[0] = len | aMt << 5 | aMc << 8 | (TUint32)aLa << 16;
	memcpy((TUint8*)w + 3, aPayload, aLen);
	Reg(EIntClr) = KIntTxSent | KIntErrors;
	for (TInt i = 0; i < (len + 3) >> 2; ++i)
		Reg(ETxMsg + 4 * i) = w[i];
	__e32_memory_barrier();
	for (TInt t = 0; t < 100; ++t)
		{
		TUint32 s = Reg(EIntStat);
		if (s & KIntErrors)
			{
			Reg(EIntClr) = s & KIntErrors;
			LastStat = s;
			return s & KIntTxInval ? KErrArgument : KErrGeneral;
			}
		if (s & KIntTxSent)
			{
			Reg(EIntClr) = KIntTxSent;
			return KErrNone;
			}
		SleepMs(1);
		}
	return KErrTimedOut;
	}

// the next received message into aBuf (40 bytes): its length, or 0 if none within aMs
static TInt Recv(TUint8* aBuf, TInt aMs)
	{
	for (TInt t = 0; t <= aMs; ++t)
		{
		if (Reg(EIntStat) & KIntRx)
			{
			TUint32 w[10];
			w[0] = Reg(ERxMsg);
			TInt len = w[0] & 0x1f;
			for (TInt i = 1; i < (len + 3) >> 2 && i < 10; ++i)
				w[i] = Reg(ERxMsg + 4 * i);
			Reg(EIntClr) = KIntRx;
			memcpy(aBuf, w, 40);
			++RxSeen;
			return len ? len : 1;
			}
		SleepMs(1);
		}
	return 0;
	}

// wait for a message with this mt/mc (and transaction aTid at byte 3, unless < 0); others are logged and dropped
static TInt Expect(TUint8 aMt, TUint8 aMc, TInt aTid, TUint8* aBuf, TInt aMs)
	{
	TUint32 start = NKern::TickCount(), limit = NKern::TimerTicks(aMs);
	while (NKern::TickCount() - start <= limit)
		{
		TInt n = Recv(aBuf, 20);
		if (!n)
			continue;
		TUint8 mt = aBuf[0] >> 5, mc = aBuf[1];
		if (mt == aMt && mc == aMc && (aTid < 0 || aBuf[3] == aTid))
			return n;
		Kern::Printf("[slim] rx: len %d mt %d mc %x: %02x %02x %02x %02x %02x %02x", aBuf[0] & 0x1f, mt, mc, aBuf[2],
			aBuf[3], aBuf[4], aBuf[5], aBuf[6], aBuf[7]);
		}
	return KErrTimedOut;
	}

// the logical address the ADSP gave the device with this enumeration address
static TInt AddrQuery(const TUint8* aEa, TUint8& aLa)
	{
	TUint8 p[7], rx[40];
	p[0] = ++Tid;
	memcpy(p + 1, aEa, 6);
	TInt r = Send(KMtDestUser, KMcAddrQuery, KLaMgr, p, 7);
	if (r != KErrNone)
		return r;
	if ((r = Expect(KMtSrcUser, KMcAddrReply, p[0], rx, 500)) < 0)
		return r;
	static const TUint8 KNone[6] = { 0, 0, 0, 0, 0, 0 };
	if (!memcompare(rx + 4, 6, KNone, 6) || rx[10] == 0xff)
		return KErrNotFound;
	aLa = rx[10];
	return KErrNone;
	}

// the value element code: slice size code | 1 << 3 | offset << 4 (Linux messaging.c slim_xfer_msg)
static TUint16 Ec(TUint aOffset, TInt aLen)
	{
	static const TUint8 KCode[16] = { 0, 1, 2, 3, 3, 4, 4, 5, 5, 5, 5, 6, 6, 6, 6, 7 };
	return (TUint16)(KCode[Max(1, Min(aLen, 16)) - 1] | 1 << 3 | (aOffset & 0xfff) << 4);
	}

static TInt ValueRead(TInt aDev, TUint aOffset, TUint8* aOut, TInt aLen);
static TInt ValueWrite(TInt aDev, TUint aOffset, const TUint8* aData, TInt aLen);
static void Take()
	{
	A64Mutex_Init(Lock, LockInit, _L("SlimNgd"), KMutexOrdGeneral3);
	NKern::ThreadEnterCS();
	Kern::MutexWait(*Lock);
	}
static void Give()
	{
	Kern::MutexSignal(*Lock);
	NKern::ThreadLeaveCS();
	}
TInt Slim_ValueRead(TInt aDev, TUint aOffset, TUint8* aOut, TInt aLen)
	{
	Take();
	TInt r = ValueRead(aDev, aOffset, aOut, aLen);
	Give();
	return r;
	}
TInt Slim_ValueWrite(TInt aDev, TUint aOffset, const TUint8* aData, TInt aLen)
	{
	Take();
	TInt r = ValueWrite(aDev, aOffset, aData, aLen);
	Give();
	return r;
	}
static TInt ValueRead(TInt aDev, TUint aOffset, TUint8* aOut, TInt aLen)
	{
	if (aDev < 0 || aDev > 1 || La[aDev] == 0xff || aLen < 1 || aLen > 16)
		return KErrNotReady;
	TUint16 ec = Ec(aOffset, aLen);
	TUint8 p[3] = { ++Tid, (TUint8)ec, (TUint8)(ec >> 8) }, rx[40];
	TInt r = Send(KMtCore, KMcReqValue, La[aDev], p, 3);
	if (r != KErrNone)
		return r;
	if ((r = Expect(KMtCore, KMcReplyValue, p[0], rx, 200)) < 0)
		return r;
	memcpy(aOut, rx + 4, aLen);
	return KErrNone;
	}

static TInt ValueWrite(TInt aDev, TUint aOffset, const TUint8* aData, TInt aLen)
	{
	if (aDev < 0 || aDev > 1 || La[aDev] == 0xff || aLen < 1 || aLen > 16)
		return KErrNotReady;
	TUint16 ec = Ec(aOffset, aLen);
	TUint8 p[18];
	p[0] = (TUint8)ec;
	p[1] = (TUint8)(ec >> 8);
	memcpy(p + 2, aData, aLen);
	return Send(KMtCore, KMcChangeValue, La[aDev], p, 2 + aLen);
	}

// the codec's 16-bit registers: the page into 0x800, then the byte at 0x800 + (aReg & 0xff) (Linux wcd934x regmap)
static TInt SetPage(TUint16 aReg)
	{
	TUint8 page = (TUint8)(aReg >> 8);
	if (page == Page)
		return KErrNone;
	TInt r = ValueWrite(0, 0x800, &page, 1);
	Page = r == KErrNone ? page : 0xff;
	return r;
	}

TInt Wcd_Read(TUint16 aReg, TUint8& aValue)
	{
	Take();
	TInt r = SetPage(aReg);
	if (r == KErrNone)
		r = ValueRead(0, 0x800 + (aReg & 0xff), &aValue, 1);
	Give();
	return r;
	}

TInt Wcd_Write(TUint16 aReg, TUint8 aValue)
	{
	Take();
	TInt r = SetPage(aReg);
	if (r == KErrNone)
		r = ValueWrite(0, 0x800 + (aReg & 0xff), &aValue, 1);
	Give();
	return r;
	}

// the interface device's registers (port setup): page 0 of its 0x400 window at 0x800 (Linux wcd934x ifc regmap)
TInt Wcd_IfWrite(TUint16 aReg, TUint8 aValue)
	{
	if (aReg >= 0x400)
		return KErrArgument;
	Take();
	TUint8 zero = 0;
	TInt r = ValueWrite(1, 0x800, &zero, 1);
	if (r == KErrNone)
		r = ValueWrite(1, 0x800 + aReg, &aValue, 1);
	Give();
	return r;
	}

// one user message to the manager, answered by GENERIC_ACK (byte 3 the transaction, byte 4 bit 0x20 = done)
static TInt UserMsg(TUint8 aMc, TUint8* aPayload, TInt aLen, TInt aTidAt)
	{
	aPayload[aTidAt] = ++Tid;
	TInt r = Send(KMtDestUser, aMc, KLaMgr, aPayload, aLen);
	if (r != KErrNone)
		return r;
	TUint8 rx[40];
	if ((r = Expect(KMtSrcUser, KMcAck, aPayload[aTidAt], rx, 500)) < 0)
		return r;
	if (!(rx[4] & 0x20))
		{
		Kern::Printf("[slim] mc %x refused: %02x", aMc, rx[4]);
		return KErrNotSupported;
		}
	return KErrNone;
	}

// a data channel between the codec's port aPort and the ADSP: connected (the codec's port a sink for playback, a
// source for capture), defined and activated (48 kHz isochronous, 16-bit: 0x24 0x20 0x83), reconfigured; or removed
TInt Slim_Channel(TBool aOn, TUint8 aPort, TUint8 aCh, TBool aSink)
	{
	if (!Slim_Ready())
		return KErrNotReady;
	Take();
	TInt r;
	TUint8 p[8];
	if (aOn)
		{
		p[0] = La[0], p[1] = aPort, p[2] = aCh;
		r = UserMsg(aSink ? KMcConnectSink : KMcConnectSrc, p, 4, 3);
		if (r == KErrNone)
			{
			p[0] = DefActClient, p[1] = 0x24, p[2] = 0x20, p[3] = 0x83, p[5] = aCh;
			r = UserMsg(KMcDefActChan, p, 6, 4);
			if (r == KErrNotSupported && DefActClient != La[0])
				{
				DefActClient = La[0];							// upstream Linux's form: the whole address
				p[0] = DefActClient, p[1] = 0x24, p[2] = 0x20, p[3] = 0x83, p[5] = aCh;
				r = UserMsg(KMcDefActChan, p, 6, 4);
				}
			}
		}
	else
		{
		p[0] = (TUint8)(2 << 6 | (La[0] & 0x1f)), p[2] = aCh;	// CHAN_CTRL remove
		r = UserMsg(KMcChanCtrl, p, 3, 1);
		p[0] = La[0], p[1] = aPort;
		TInt d = UserMsg(KMcDisconnect, p, 3, 2);
		if (r == KErrNone)
			r = d;
		}
	if (r == KErrNone)
		{
		p[1] = La[0];
		r = UserMsg(KMcReconfigNow, p, 2, 0);
		}
	Give();
	Kern::Printf("[slim] channel %d (port %d %s) %s -> %d", aCh, aPort, aSink ? "sink" : "source", aOn ? "on" : "off", r);
	return r;
	}

static TInt Run()
	{
	Step = 1;													// the codec's clock and reset
	TInt r = Rpmh_Set("lnbclka2", 4, 1);
	Kern::Printf("[slim] codec MCLK (lnbclka2) on -> %d", r);
	volatile TUint32& ctl = *(volatile TUint32*)A64_Io(KWcdReset);
	volatile TUint32& io = *(volatile TUint32*)A64_Io(KWcdReset + 4);
	io = 0;
	ctl = 0x200;												// GPIO output, no pull: reset asserted
	SleepMs(20);
	io = 2;
	SleepMs(20);

	Step = 2;													// the NGD, register mode
	Ver = *(volatile TUint32*)A64_Io(KSlim) >> 16;
	NgdOff = Ver ? 0x1000 : 0x800;
	Kern::Printf("[slim] controller version %x, NGD at +%x: cfg %x status %x", Ver, NgdOff, Reg(ECfg), Reg(EStatus));
	Reg(EIntEn) = KIntErrors | KIntIeVe | KIntRx | KIntTxSent;
	Reg(ERxMsgqCfg) = Reg(ERxMsgqCfg) | 0x10000;
	Reg(EIntClr) = 0xffffffff;
	Reg(ECfg) = 1;
	__e32_memory_barrier();

	Step = 3;													// the satellite handshake
	TUint8 rx[40];
	if ((r = Expect(KMtSrcUser, KMcMasterCap, -1, rx, 2000)) < 0)
		return Fail(r, "master capability");
	static const TUint8 KSat[4] = { 0xd9, 0xc5, 0x01, 0x01 };	// the satellite magic, version 1, protocol 1
	if ((r = Send(KMtSrcUser, KMcReportSat, KLaMgr, KSat, 4)) != KErrNone)
		return Fail(r, "report satellite");
	for (TInt t = 0; t < 100 && !(Reg(EStatus) & 2); ++t)
		SleepMs(10);
	if (!(Reg(EStatus) & 2))
		return Fail(KErrTimedOut, "logical address");
	Kern::Printf("[slim] satellite up: status %x", Reg(EStatus));

	Step = 4;													// the codec's devices
	for (TInt d = 0; d < 2; ++d)
		{
		r = KErrNotFound;
		for (TInt t = 0; t < 10 && r != KErrNone; ++t)
			if ((r = AddrQuery(KEa[d], La[d])) != KErrNone)
				SleepMs(100);
		Kern::Printf("[slim] %s logical address %x -> %d", d ? "IFD" : "PGD", La[d], r);
		if (r != KErrNone)
			return Fail(r, "address query");
		}

	Step = 5;													// the chip ID over value elements
	TUint8 id[4];
	for (TInt i = 0; i < 4 && r == KErrNone; ++i)
		r = Wcd_Read((TUint16)(0x21 + i), id[i]);
	if (r != KErrNone)
		return Fail(r, "chip id");
	ChipMinor = (TUint16)(id[0] | id[1] << 8);
	ChipMajor = (TUint16)(id[2] | id[3] << 8);
	Kern::Printf("[slim] WCD934x chip id major %x minor %x", ChipMajor, ChipMinor);
	Step = 6;
	Error = KErrNone;
	return KErrNone;
	}

static void RunDfcFn(TAny*) { Run(); Running = EFalse; }
static TDfc RunDfc(RunDfcFn, NULL, 1);

// HAL SlimStart: the ADSP powered the bus (HWHUB). Our side starts at the first use (Slim_Ensure), not now: brought up
// at boot, it raced the Wi-Fi firmware's start ~25 s later -- the MSA assign then reset the SoC into crash-dump mode on
// 3 of 4 boots (2026-12-03; started after Wi-Fi it runs fine, calls included).
// shortcut: the cause inside that race is not known; find it before Wi-Fi restarts (modem recovery) meet a running
// SLIMbus in practice.
static volatile TBool Powered;
TInt Slim_Start()
	{
	Powered = ETrue;
	Kern::Printf("[slim] bus powered by the ADSP; our side starts at the first audio use");
	return KErrNone;
	}

// our side up now, in the caller's thread (the first call or recording); KErrNotReady before the ADSP powered the bus
TInt Slim_Ensure()
	{
	if (Step == 6 && !Running)
		return KErrNone;
	if (!Powered || Running)
		return KErrNotReady;
	Step = Error = 0;
	La[0] = La[1] = 0xff;
	Page = 0xff;
	Running = ETrue;
	TInt r = Run();
	Running = EFalse;
	return r;
	}

// the monitor's "audio slim start": the same, on its own thread
TInt Slim_StartNow()
	{
	if (Running)
		return KErrInUse;
	if (Step == 6)
		return KErrNone;										// already up
	if (!Queue)
		{
		TInt r = Kern::DynamicDfcQCreate(Queue, 24, _L8("SlimNgd"));
		if (r != KErrNone)
			return r;
		RunDfc.SetDfcQ(Queue);
		}
	Step = Error = 0;
	La[0] = La[1] = 0xff;
	Page = 0xff;
	Running = ETrue;
	RunDfc.Enque();
	return KErrNone;
	}

TBool Slim_Ready() { return Step == 6 && !Running; }

void Slim_Report(void (*aSay)(const char*, ...))
	{
	aSay("slim: step %d error %d%s; version %x, NGD +%x; LA pgd %x ifd %x; chip %x.%x; rx %d, last error stat %x",
		Step, Error, Running ? " (running)" : "", Ver, NgdOff, La[0], La[1], ChipMajor, ChipMinor, RxSeen, LastStat);
	if (NgdOff)
		aSay("slim ngd: cfg %x status %x int en %x stat %x", Reg(ECfg), Reg(EStatus), Reg(EIntEn), Reg(EIntStat));
	}

static TA64DevState Status(TDes8& aDetail)
	{
	static const char* const KSteps[] = { "off", "codec reset", "NGD on", "handshake", "addresses", "chip id", "up" };
	A64Device_Format(aDetail, "SLIMbus satellite %s", KSteps[Step]);
	if (Step == 6)
		A64Device_Format(aDetail, ", WCD934x %x.%x", ChipMajor, ChipMinor);
	if (Error)
		A64Device_Format(aDetail, ", error %d", Error);
	return Error ? EA64DevError : Step == 6 ? EA64DevOk : Step ? EA64DevStarting : EA64DevOff;
	}
A64_DEVICE("slim", "Audio SLIMbus", "qcom_slim_ngd", Status);

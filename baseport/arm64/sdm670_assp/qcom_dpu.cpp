// SPDX-License-Identifier: Apache-2.0
//
// qcom_dpu.cpp -- the SDM670 display processor (DPU 4.1), stage DP1 of docs hardware/display.md: can the DPU scan out
// a buffer we allocate, and flip between buffers? ABL leaves VIG0 -> LM_0 -> CTL_0 -> PP_0 -> INTF_1 running in command
// mode with pingpong autorefresh, reading its splash at physical 0x9c000000 (the display SMMU bank passes physical
// addresses through). Nothing here runs at boot: monitor commands only, polled (interrupts are DP2).
//   dpu                     status: CTLs, VIG0, PP_0 counters and autorefresh, interrupt status, VBIF errors, buffers
//   dpu buf <n>             buffer n (0..2): a copy of the splash with n colour bands across the middle third (0 = an
//                           identical copy), cleaned to memory; prints its physical address
//   dpu flip <phys> [kick] [mask <hex>]   VIG0 -> phys (the splash or a buffer): without kick, SRC0_ADDR + CTL_FLUSH
//                           under autorefresh; with kick, Linux's command-mode commit (autorefresh off, FLUSH, START,
//                           autorefresh back on). mask: the flush bits (default VIG0 only)
//   dpu misr                CRCs of LM_0's and INTF_1's output (MISR) over two frames
//   dpu fliptest [kick]     buffers 1 and 2 alternated 120 times; latch latency, frames, mid-frame latches
// Facts (offsets, bits, the order of the command-mode kick and of turning autorefresh off) from Linux
// drivers/gpu/drm/msm/disp/dpu1 (dpu_hw_{sspp,ctl,pingpong,lm,intf,vbif,util}.c, dpu_encoder_phys_cmd.c); the code is
// ours.
// shortcut: ABL's pipeline (VIG0, LM_0, CTL_0, PP_0, INTF_1) is hard-wired and checked, not discovered; DP2 owns it.
#include <kernel/kern_priv.h>
#include <kernel/cache.h>
#include <platform.h>
#include "board.h"
#include "a64_dbgmon.h"

const TUint32 KMdssIntr = 0x0ae00010;							// MDSS HW_INTR_STATUS: bit 0 DPU
const TUint32 KTop = 0x0ae01000, KCtl = 0x0ae02000, KVig0 = 0x0ae05000, KLm0 = 0x0ae45000, KIntf1 = 0x0ae6b800;
const TUint32 KPp0 = 0x0ae71000, KVbif = 0x0aeb0000;
enum { EHwRev = 0, EIntr2En = 0x08, EIntr2Status = 0x0c, EIntr2Clear = 0x2c, EIntrEn = 0x10, EIntrStatus = 0x14,
	EIntrClear = 0x18 };										// MDP top
enum { ELayerLm0 = 0, ELayerLm1 = 4, ETop = 0x14, EFlush = 0x18, EStart = 0x1c, EPrepare = 0xd0, ELayerExtLm0 = 0x40 };
enum { ESrcSize = 0, ESrc0 = 0x14, EStride0 = 0x24, EFormat = 0x30, EOpMode = 0x38 };	// SSPP
enum { ETeEn = 0, ESyncVsync = 4, EIntCount = 0x14, ELineCount = 0x2c, EAutoRefresh = 0x30 };	// pingpong
enum { ELmMisrCtrl = 0x310, ELmMisrSig = 0x314, EIntfMisrCtrl = 0x180, EIntfMisrSig = 0x184 };
enum { EVbifVersion = 0, EXinPndErr = 0x190, EXinSrcErr = 0x194, EXinHalt1 = 0x204 };
const TUint32 KPpDone = 1u << 8, KRdPtr = 1u << 12, KUnderrun = 1u << 26;	// INTR: PP_0 done/rd_ptr, INTF_1 underrun
const TUint32 KCtl0Start = 1u << 9;							// INTR2
const TUint32 KFlushVig0 = 1;
const TUint32 KExtTe = 1u << 20;								// PP_SYNC_CONFIG_VSYNC: external TE
const TUint32 KMisrRun = 1u << 31 | 1u << 8 | 1, KMisrClear = 1u << 10, KMisrDone = 1u << 9;	// free run, enable, 1 frame
const TUint32 KTimeoutUs = 84000;								// Linux KICKOFF_TIMEOUT_MS
const TInt KW = 1080, KH = 2160, KStride = 4320;
const TUint32 KSize = KStride * KH;							// 0x8e6000
const TUint32 KSplash = 0x9c000000, KCarveEnd = 0x9e400000;
const TInt KBufs = 3;

static volatile TUint32& R(TUint32 aPhys) { return *(volatile TUint32*)A64_Io(aPhys); }
static volatile TUint32& Ctl(TInt aN, TUint32 aOff) { return R(KCtl + 0x200 * aN + aOff); }

static TBool Eq(const TPtrC8& aWord, const char* aLit)
	{
	TInt n = 0;
	while (aLit[n])
		++n;
	return aWord.Length() == n && memcompare(aWord.Ptr(), n, (const TUint8*)aLit, n) == 0;
	}

static TUint32 Elapsed(TUint32 aT0)								// microseconds since FastCounter() was aT0
	{
	return (TUint32)((TUint64)(TUint32)(NKern::FastCounter() - aT0) * 1000000 / NKern::FastCounterFrequency());
	}

static TInt WaitSet(TUint32 aReg, TUint32 aMask)				// a status bit, at most one kick timeout
	{
	TUint32 t0 = NKern::FastCounter();
	while (!(R(aReg) & aMask))
		if (Elapsed(t0) > KTimeoutUs)
			return KErrTimedOut;
	return KErrNone;
	}

static TInt NextPpDone()										// the end of the next frame transfer
	{
	R(KTop + EIntrClear) = KPpDone;
	return WaitSet(KTop + EIntrStatus, KPpDone);
	}

struct SBuf { TPhysAddr iPhys; TUint32* iLin; };
static SBuf Bufs[KBufs];
static TUint32 SavedAr;										// PP_0 autorefresh while a kick holds it off

static TInt Pipeline()										// still ABL's: CTL_0 -> INTF_1 command mode, VIG0 on LM_0
	{
	TUint32 top = Ctl(0, ETop);
	return ((top >> 4) & 0xf) == 2 && (top & 1u << 17) && (Ctl(0, ELayerLm0) & 7) ? KErrNone : KErrNotReady;
	}

// Linux's order: external TE off, autorefresh off, wait until the frame in flight is out (write pointer 0 or past the
// last line), TE back on
static TInt ArOff()
	{
	TUint32 ar = R(KPp0 + EAutoRefresh);
	if (!(ar >> 31))
		return KErrNone;
	SavedAr = ar;
	TUint32 vs = R(KPp0 + ESyncVsync);
	R(KPp0 + ESyncVsync) = vs & ~KExtTe;
	R(KPp0 + EAutoRefresh) = 0;
	TInt r = KErrNone;
	TUint32 t0 = NKern::FastCounter();
	for (TUint32 line; (line = R(KPp0 + ELineCount) & 0xffff) > 0 && line < (TUint32)KH; )
		if (Elapsed(t0) > KTimeoutUs)
			{
			r = KErrTimedOut;
			break;
			}
	R(KPp0 + ESyncVsync) = vs;
	return r;
	}

// autorefresh back as it was. Returns 0 if frames come by themselves again, 1 if it took a START, else KErrTimedOut
static TInt ArOn()
	{
	if (!SavedAr)
		return 0;
	R(KPp0 + EAutoRefresh) = SavedAr;
	SavedAr = 0;
	if (NextPpDone() == KErrNone && NextPpDone() == KErrNone)
		return 0;
	Ctl(0, EStart) = 1;
	return NextPpDone() == KErrNone && NextPpDone() == KErrNone ? 1 : KErrTimedOut;
	}

struct SFlip { TUint32 iPending; TUint32 iUs; TInt iFrames; TUint32 iLine; };	// FLUSH right after the write, latch time

// the flush is armed; wait until the CTL takes it (its FLUSH bits clear), counting the frames that end meanwhile
static TInt WaitLatch(TUint32 aMask, SFlip& aF)
	{
	TUint32 t0 = NKern::FastCounter();
	aF.iFrames = 0;
	while (Ctl(0, EFlush) & aMask)
		{
		if (R(KTop + EIntrStatus) & KPpDone)
			{
			R(KTop + EIntrClear) = KPpDone;
			++aF.iFrames;
			}
		if (Elapsed(t0) > KTimeoutUs)
			return KErrTimedOut;
		}
	aF.iUs = Elapsed(t0);
	return KErrNone;
	}

static TInt Show(TUint32 aPhys, TBool aKick, TUint32 aMask, SFlip& aF)
	{
	if (!aKick)												// under autorefresh: the next autorefresh frame latches
		{
		R(KTop + EIntrClear) = KPpDone;
		aF.iLine = R(KPp0 + ELineCount) & 0xffff;
		R(KVig0 + ESrc0) = aPhys;
		Ctl(0, EFlush) = aMask;
		aF.iPending = Ctl(0, EFlush);
		return WaitLatch(aMask, aF);
		}
	// Linux's command-mode commit: PREPARE, the frame in flight out, program, FLUSH + START, the frame transferred
	Ctl(0, EPrepare) = 1;
	TInt r = ArOff();
	if (r != KErrNone)
		return r;
	aF.iLine = R(KPp0 + ELineCount) & 0xffff;
	R(KVig0 + ESrc0) = aPhys;
	R(KTop + EIntrClear) = KPpDone;
	R(KTop + EIntr2Clear) = KCtl0Start;
	Ctl(0, EFlush) = aMask;
	aF.iPending = Ctl(0, EFlush);
	Ctl(0, EStart) = 1;
	if ((r = WaitLatch(aMask, aF)) != KErrNone)
		return r;
	if (!aF.iFrames && !(R(KTop + EIntrStatus) & KPpDone))	// this frame's pp_done (the flag was cleared above)
		{
		r = WaitSet(KTop + EIntrStatus, KPpDone);
		++aF.iFrames;
		}
	return r;
	}

static void RestoreSplash()									// after a failure: the splash, autorefresh as ABL left it
	{
	R(KVig0 + ESrc0) = KSplash;
	Ctl(0, EFlush) = KFlushVig0;
	if (SavedAr || NextPpDone() != KErrNone)				// autorefresh held off, or no frames come: kick one
		{
		Ctl(0, EStart) = 1;
		NextPpDone();
		}
	TInt ar = ArOn();
	A64Mon_Say("dpu: splash restored (FLUSH %08x, VIG0 %08x, autorefresh %08x: %d)", (TUint32)Ctl(0, EFlush),
		(TUint32)R(KVig0 + ESrc0), (TUint32)R(KPp0 + EAutoRefresh), ar);
	}

static TBool Known(TUint32 aPhys)							// only the splash or our buffers go out
	{
	if (aPhys == KSplash)
		return ETrue;
	for (TInt i = 0; i < KBufs; ++i)
		if (Bufs[i].iLin && Bufs[i].iPhys == aPhys)
			return ETrue;
	return EFalse;
	}

static void Status()
	{
	A64Mon_Say("dpu: rev %08x mdss intr %08x; intr en %08x st %08x; intr2 en %08x st %08x", (TUint32)R(KTop + EHwRev),
		(TUint32)R(KMdssIntr), (TUint32)R(KTop + EIntrEn), (TUint32)R(KTop + EIntrStatus), (TUint32)R(KTop + EIntr2En),
		(TUint32)R(KTop + EIntr2Status));
	for (TInt n = 0; n < 5; ++n)
		if (Ctl(n, ETop) || Ctl(n, ELayerLm0) || Ctl(n, ELayerLm1))
			A64Mon_Say("ctl%d: top %08x layer lm0 %08x lm1 %08x ext lm0 %08x flush %08x start %08x", n,
				(TUint32)Ctl(n, ETop), (TUint32)Ctl(n, ELayerLm0), (TUint32)Ctl(n, ELayerLm1),
				(TUint32)Ctl(n, ELayerExtLm0), (TUint32)Ctl(n, EFlush), (TUint32)Ctl(n, EStart));
	A64Mon_Say("vig0: src0 %08x size %08x stride %08x format %08x op %08x (stage on lm0 %d); pipeline %d",
		(TUint32)R(KVig0 + ESrc0), (TUint32)R(KVig0 + ESrcSize), (TUint32)R(KVig0 + EStride0),
		(TUint32)R(KVig0 + EFormat), (TUint32)R(KVig0 + EOpMode), Ctl(0, ELayerLm0) & 7, Pipeline());
	TUint32 c0 = R(KPp0 + EIntCount), l0 = R(KPp0 + ELineCount);
	NKern::Sleep(NKern::TimerTicks(20));
	A64Mon_Say("pp0: te %d vsync %08x autorefresh %08x; rd_ptr frame %d line %d -> frame %d line %d; wr line %d -> %d",
		(TInt)R(KPp0 + ETeEn), (TUint32)R(KPp0 + ESyncVsync), (TUint32)R(KPp0 + EAutoRefresh), c0 >> 16,
		c0 & 0xffff, (TUint32)R(KPp0 + EIntCount) >> 16, (TUint32)R(KPp0 + EIntCount) & 0xffff, l0 & 0xffff,
		(TUint32)R(KPp0 + ELineCount) & 0xffff);
	A64Mon_Say("vbif: version %08x xin pnd_err %08x src_err %08x halt1 %08x; misr lm %08x/%08x intf %08x/%08x",
		(TUint32)R(KVbif + EVbifVersion), (TUint32)R(KVbif + EXinPndErr), (TUint32)R(KVbif + EXinSrcErr),
		(TUint32)R(KVbif + EXinHalt1), (TUint32)R(KLm0 + ELmMisrCtrl), (TUint32)R(KLm0 + ELmMisrSig),
		(TUint32)R(KIntf1 + EIntfMisrCtrl), (TUint32)R(KIntf1 + EIntfMisrSig));
	for (TInt i = 0; i < KBufs; ++i)
		if (Bufs[i].iLin)
			A64Mon_Say("buf %d: 0x%08x%s", i, Bufs[i].iPhys, Bufs[i].iPhys == R(KVig0 + ESrc0) ? " (VIG0)" : "");
	}

static void Buf(TInt aN)
	{
	if (aN < 0 || aN >= KBufs)
		{
		A64Mon_Say("dpu buf: 0..%d", KBufs - 1);
		return;
		}
	SBuf& b = Bufs[aN];
	if (!b.iLin)
		{
		DPlatChunkHw* c = NULL;
		TInt r = Epoc::AllocPhysicalRam(KSize, b.iPhys, 12);
		if (r == KErrNone && (r = DPlatChunkHw::New(c, b.iPhys, KSize, EMapAttrSupRw | EMapAttrCachedMax)) != KErrNone)
			Epoc::FreePhysicalRam(b.iPhys, KSize);
		if (r != KErrNone)
			{
			A64Mon_Say("dpu buf %d: %d bytes -> %d", aN, KSize, r);
			return;
			}
		b.iLin = (TUint32*)c->LinearAddress();
		}
	if (b.iPhys < KCarveEnd && b.iPhys + KSize > KSplash)		// RAM banks stop below the carve-out: never expected
		{
		A64Mon_Say("dpu buf %d: 0x%08x is inside the splash carve-out", aN, b.iPhys);
		return;
		}
	TUint32 t0 = NKern::FastCounter();
	memcpy(b.iLin, (const TAny*)A64_Io(KSplash), KSize);
	static const TUint32 KColour[KBufs] = { 0xffff0000, 0xff00ff00, 0xff0000ff };	// a8r8g8b8: red, green, blue
	for (TInt k = 0; k < aN; ++k)							// band k: rows 740 + 240k .. +200, in the middle third
		for (TInt y = KH / 3 + 20 + 240 * k; y < KH / 3 + 220 + 240 * k; ++y)
			for (TInt x = 0; x < KW; ++x)
				b.iLin[y * (KStride / 4) + x] = KColour[k];
	Cache::SyncMemoryBeforeDmaWrite((TLinAddr)b.iLin, KSize);	// the DPU doesn't snoop
	A64Mon_Say("dpu buf %d: phys 0x%08x, %d bands (%d ms)", aN, b.iPhys, aN, Elapsed(t0) / 1000);
	}

static void Flip(TUint32 aPhys, TBool aKick, TUint32 aMask)
	{
	if (!Known(aPhys))
		{
		A64Mon_Say("dpu flip: 0x%08x is neither the splash nor a buffer (dpu buf <n>)", aPhys);
		return;
		}
	SFlip f = { 0, 0, 0, 0 };
	TUint32 was = R(KVig0 + ESrc0);
	TInt r = Show(aPhys, aKick, aMask, f);
	TUint32 now = R(KVig0 + ESrc0), flush = Ctl(0, EFlush);
	TInt ar = aKick && r == KErrNone ? ArOn() : 0;
	A64Mon_Say("dpu flip %08x -> %08x%s mask %08x: %d; FLUSH after write %08x, now %08x; latched in %d us, %d frames"
		", wr line %d; VIG0 reads %08x; autorefresh %08x (%d)", was, aPhys, aKick ? " kick" : "", aMask, r,
		f.iPending, flush, f.iUs, f.iFrames, f.iLine, now, (TUint32)R(KPp0 + EAutoRefresh), ar);
	if (r != KErrNone && !aKick)
		{
		R(KVig0 + ESrc0) = was;								// the old address stays the active one
		Ctl(0, EFlush) = aMask;
		A64Mon_Say("dpu flip: not latched under autorefresh; VIG0 back to %08x; try: dpu flip 0x%08x kick", was, aPhys);
		}
	else if (r != KErrNone || ar < 0)
		RestoreSplash();
	}

static void Misr()
	{
	R(KLm0 + ELmMisrCtrl) = KMisrClear;
	R(KIntf1 + EIntfMisrCtrl) = KMisrClear;
	R(KLm0 + ELmMisrCtrl) = KMisrRun;
	R(KIntf1 + EIntfMisrCtrl) = KMisrRun | 1u << 24;			// INTF input select 1 (Linux's encoder MISR)
	TInt frames = 0, r = KErrNone;
	while (r == KErrNone && frames < 6)						// the frame that was running when it started is partial
		if ((r = NextPpDone()) == KErrNone && ++frames >= 2 && (R(KLm0 + ELmMisrCtrl) & KMisrDone))
			break;
	TUint32 lm1 = R(KLm0 + ELmMisrSig), in1 = R(KIntf1 + EIntfMisrSig);
	if (r == KErrNone)
		r = NextPpDone();
	TUint32 lm2 = R(KLm0 + ELmMisrSig), in2 = R(KIntf1 + EIntfMisrSig);
	A64Mon_Say("dpu misr: lm %08x %08x (ctrl %08x) intf %08x %08x (ctrl %08x); %d frames + 1, %d; %s; VIG0 %08x", lm1,
		lm2, (TUint32)R(KLm0 + ELmMisrCtrl), in1, in2, (TUint32)R(KIntf1 + EIntfMisrCtrl), frames, r,
		r != KErrNone ? "no frames" : lm1 == lm2 ? "stable" : "CHANGING", (TUint32)R(KVig0 + ESrc0));
	}

// buffers 1 and 2 alternated 120 times, each flip as soon as the last one latched. A latch with no frame end between
// the write and the latch while the write pointer was mid-frame (0 < line < height) would have switched buffers inside
// a transfer: a tear
static void FlipTest(TBool aKick)
	{
	if (!Bufs[1].iLin || !Bufs[2].iLin)
		{
		A64Mon_Say("dpu fliptest: needs dpu buf 1 and dpu buf 2");
		return;
		}
	const TInt KFlips = 120;
	TInt done = 0, frames = 0, hist[3] = { 0, 0, 0 }, torn = 0, r = KErrNone;
	TUint32 minUs = 0xffffffff, maxUs = 0, sumUs = 0, t0 = NKern::FastCounter();
	R(KTop + EIntrClear) = KUnderrun;
	for (; done < KFlips; ++done)
		{
		SFlip f = { 0, 0, 0, 0 };
		if ((r = Show(Bufs[1 + (done & 1)].iPhys, aKick, KFlushVig0, f)) != KErrNone)
			break;
		frames += f.iFrames;
		++hist[f.iFrames < 2 ? f.iFrames : 2];
		torn += !aKick && !f.iFrames && f.iLine > 0 && f.iLine < (TUint32)KH;
		minUs = Min(minUs, f.iUs);
		maxUs = Max(maxUs, f.iUs);
		sumUs += f.iUs;
		}
	TUint32 ms = Elapsed(t0) / 1000;
	TInt ar = aKick && r == KErrNone ? ArOn() : 0;
	A64Mon_Say("dpu fliptest%s: %d/%d latched (%d) in %d ms, %d frames; per flip 0/1/2+ frames %d/%d/%d; us"
		" min %d avg %d max %d; mid-frame %d", aKick ? " kick" : "", done, KFlips, r, ms, frames, hist[0],
		hist[1], hist[2], done ? minUs : 0, done ? sumUs / done : 0, maxUs, torn);
	A64Mon_Say("dpu fliptest: underrun %d, vbif pnd_err %08x src_err %08x, autorefresh %d", !!(R(KTop + EIntrStatus) &
		KUnderrun), (TUint32)R(KVbif + EXinPndErr), (TUint32)R(KVbif + EXinSrcErr), ar);
	SFlip f = { 0, 0, 0, 0 };
	if (r != KErrNone || ar < 0 || Show(KSplash, EFalse, KFlushVig0, f) != KErrNone)
		RestoreSplash();
	}

void Dpu_Monitor(TInt aArgc, const TPtrC8* aArg, const TUint64* aNum)
	{
	if (aArgc < 2)
		{
		Status();
		return;
		}
	if (Pipeline() != KErrNone)
		{
		A64Mon_Say("dpu: CTL_0 top %08x layer %08x is not ABL's pipeline; refusing", (TUint32)Ctl(0, ETop),
			(TUint32)Ctl(0, ELayerLm0));
		return;
		}
	if (Eq(aArg[1], "buf") && aArgc >= 3)
		Buf((TInt)aNum[2]);
	else if (Eq(aArg[1], "flip") && aArgc >= 3)
		{
		TBool kick = EFalse;
		TUint32 mask = KFlushVig0;
		for (TInt i = 3; i < aArgc; ++i)
			if (Eq(aArg[i], "kick"))
				kick = ETrue;
			else if (Eq(aArg[i], "mask") && i + 1 < aArgc)
				mask = (TUint32)aNum[++i];
		Flip((TUint32)aNum[2], kick, mask);
		}
	else if (Eq(aArg[1], "misr"))
		Misr();
	else if (Eq(aArg[1], "fliptest"))
		FlipTest(aArgc >= 3 && Eq(aArg[2], "kick"));
	else
		A64Mon_Say("dpu [buf <n> | flip <phys> [kick] [mask <hex>] | misr | fliptest [kick]]");
	}

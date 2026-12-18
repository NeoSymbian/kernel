// SPDX-License-Identifier: Apache-2.0
//
// qcom_dpu.cpp -- the SDM670 display processor (DPU 4.1), docs hardware/display.md. ABL leaves VIG0 -> LM_0 -> CTL_0 ->
// PP_0 -> INTF_1 running in command mode with pingpong autorefresh, reading its splash at physical 0x9c000000 (the
// display SMMU bank passes physical addresses through).
// DP2: the NeoDisplay LDD's hardware (neo_display_hw.h). Autorefresh stays on; a flip is VIG0 SRC0_ADDR + CTL_0 FLUSH
// (VIG0 bit), which the next autorefresh frame latches (DP1: 120/120, one frame each, never mid-frame). The MDSS
// interrupt (SPI 83) gives the frame boundary (pp_done by default: "dpu irq src") and counts underruns; at each boundary
// a clear FLUSH bit means the last flip is on screen. Closing the channel puts the splash back.
// DP1's monitor commands (polled; refused while the interrupt is on, since its handler clears the status bits):
//   dpu                     status: CTLs, VIG0, PP_0 counters and autorefresh, interrupt status, VBIF errors, buffers,
//                           the interrupt counts, the LDD channel
//   dpu irq [src <bit>]     one second with every PP_0 frame interrupt on: counts, rates, intervals, phase after
//                           pp_done (bits 8 pp_done, 12 rd_ptr, 16 wr_ptr, 20 autorefresh done, 26 INTF_1 underrun);
//                           src: which of 8/12/16/20 is the LDD's frame boundary
//   dpu vsynctest           120 frame boundaries with timestamps (d_display.cpp)
//   dpu presenttest [n]     the LDD's present path from the kernel: n (120) frames of a moving bar (d_display.cpp)
//   dpu buf <n>             buffer n (0..2): a copy of the splash with n colour bands across the middle third (0 = an
//                           identical copy), cleaned to memory; prints its physical address
//   dpu flip <phys> [kick] [mask <hex>]   VIG0 -> phys (the splash or a buffer): without kick, SRC0_ADDR + CTL_FLUSH
//                           under autorefresh; with kick, Linux's command-mode commit (autorefresh off, FLUSH, START,
//                           autorefresh back on). mask: the flush bits (default VIG0 only)
//   dpu misr                CRCs of LM_0's and INTF_1's output (MISR) over two frames
//   dpu pipes               DP5: every pipe's registers (VIG1's scaler and CSC too), LM_0, CTL_0, underruns (read-only)
//   dpu fliptest [kick]     buffers 1 and 2 alternated 120 times; latch latency, frames, mid-frame latches
//   dpu planetest [kick] [steps] [secs]   DP3 (d_display.cpp): a 4-plane commit vs the CPU's picture of it on VIG0, by
//                           MISR; kick: commit the command-mode way (autorefresh off, FLUSH + START), not under
//                           autorefresh; steps: the diagnosis (one plane at a time, each pipe, format, crop, position, z);
//                           colors: solid colours DMA2 vs VIG0, the background via DMA2, a card's offset, the registers
// DP3: NeoDisplayHw_Commit stacks up to 4 planes on LM_0: VIG0, DMA2, DMA1, DMA0 at blend stages 1..4.
// DP5: a video plane (NV12, or a size on screen other than its crop's) goes on VIG1 instead: QSEED3 scales it
// (bilinear), the 10-bit CSC converts NV12 (BT.601 or BT.709, limited range) to RGB (KNeoDisplayCapVideo).
// Facts (offsets, bits, the order of the command-mode kick and of turning autorefresh off) from Linux
// drivers/gpu/drm/msm/disp/dpu1 (dpu_hw_{sspp,ctl,pingpong,lm,intf,vbif,util}.c, dpu_encoder_phys_cmd.c); the code is
// ours.
// shortcut: ABL's pipeline (VIG0, LM_0, CTL_0, PP_0, INTF_1) is hard-wired and checked, not discovered; DP2 owns it.
#include <kernel/kern_priv.h>
#include <kernel/cache.h>
#include <platform.h>
#include "board.h"
#include "a64_dbgmon.h"
#include "a64_platform.h"
#include "neo_display_hw.h"

const TUint32 KMdssIntr = 0x0ae00010;							// MDSS HW_INTR_STATUS: bit 0 DPU
const TUint32 KTop = 0x0ae01000, KCtl = 0x0ae02000, KVig0 = 0x0ae05000, KLm0 = 0x0ae45000, KIntf1 = 0x0ae6b800;
const TUint32 KPp0 = 0x0ae71000, KVbif = 0x0aeb0000;
enum { EHwRev = 0, EIntr2En = 0x08, EIntr2Status = 0x0c, EIntr2Clear = 0x2c, EIntrEn = 0x10, EIntrStatus = 0x14,
	EIntrClear = 0x18 };										// MDP top
const TUint32 KDma0 = 0x0ae25000, KDma1 = 0x0ae27000, KDma2 = 0x0ae29000, KVig1 = 0x0ae07000;
enum { ELayerLm0 = 0, ELayerLm1 = 4, ETop = 0x14, EFlush = 0x18, EStart = 0x1c, EPrepare = 0xd0, ELayerExtLm0 = 0x40,
	ELayerExt2Lm0 = 0x70, ELayerExt3Lm0 = 0xa0 };
enum { ESrcSize = 0, ESrcXy = 0x08, EOutSize = 0x0c, EOutXy = 0x10, ESrc0 = 0x14, ESrc1 = 0x18, EStride0 = 0x24, EFormat = 0x30,
	EUnpack = 0x34, EOpMode = 0x38, EPixExtC0 = 0x100, EPixExtC1C2 = 0x110, EPixExtC3 = 0x120, EMultiRect = 0x170 };	// SSPP
enum { ETeEn = 0, ESyncVsync = 4, EIntCount = 0x14, ERdPtrIrq = 0x20, EWrPtrIrq = 0x24, ELineCount = 0x2c,
	EAutoRefresh = 0x30 };										// pingpong
enum { ELmOpMode = 0, ELmMisrCtrl = 0x310, ELmMisrSig = 0x314, EIntfMisrCtrl = 0x180, EIntfMisrSig = 0x184 };
enum { EVbifVersion = 0, EXinPndErr = 0x190, EXinSrcErr = 0x194, EXinHalt1 = 0x204 };
const TUint32 KPpDone = 1u << 8, KRdPtr = 1u << 12, KUnderrun = 1u << 26;	// INTR: PP_0 done/rd_ptr, INTF_1 underrun
const TUint32 KWrPtr = 1u << 16, KArDone = 1u << 20;			// INTR: PP_0 wr_ptr, autorefresh done
const TUint32 KIntId = 115;									// MDSS: SPI 83 (DTB <0 0x53 4>), level high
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

// aProgram(aArg) writes the double-buffered registers; then the flush (aMask) arms them
static TInt Latch(void (*aProgram)(TAny*), TAny* aArg, TBool aKick, TUint32 aMask, SFlip& aF)
	{
	if (!aKick)												// under autorefresh: the next autorefresh frame latches
		{
		R(KTop + EIntrClear) = KPpDone;
		aF.iLine = R(KPp0 + ELineCount) & 0xffff;
		aProgram(aArg);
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
	aProgram(aArg);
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

static void SetVig0(TAny* aPhys) { R(KVig0 + ESrc0) = (TUint32)(TLinAddr)aPhys; }

static TInt Show(TUint32 aPhys, TBool aKick, TUint32 aMask, SFlip& aF)
	{
	return Latch(SetVig0, (TAny*)(TLinAddr)aPhys, aKick, aMask, aF);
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

// what each pipe and LM_0 are set to (DP3 diagnosis: VIG0's colour blocks vs the DMA pipes)
static void DumpPipes()
	{
	static const TUint32 KBase[5] = { KVig0, KDma0, KDma1, KDma2, KVig1 };
	static const char* const KName[5] = { "vig0", "dma0", "dma1", "dma2", "vig1" };
	for (TInt i = 0; i < 5; ++i)
		{
		TUint32 b = KBase[i];
		A64Mon_Say("%s: fmt %08x unpack %08x op %08x src %08x xy %08x size %08x out %08x at %08x stride %08x cc %08x"
			" ubwc %08x fetch %08x dec %08x", KName[i], (TUint32)R(b + EFormat), (TUint32)R(b + EUnpack),
			(TUint32)R(b + EOpMode), (TUint32)R(b + ESrc0), (TUint32)R(b + ESrcXy), (TUint32)R(b + ESrcSize),
			(TUint32)R(b + EOutSize), (TUint32)R(b + EOutXy), (TUint32)R(b + EStride0), (TUint32)R(b + 0x3c),
			(TUint32)R(b + 0x44), (TUint32)R(b + 0x48), (TUint32)R(b + 0xb4));
		A64Mon_Say("%s: pe c0 %08x %08x %08x c12 %08x %08x %08x c3 %08x %08x %08x; multirect %08x; qos %08x %08x %08x %08x;"
			" cdp %08x ts %08x", KName[i], (TUint32)R(b + 0x100), (TUint32)R(b + 0x104), (TUint32)R(b + 0x108),
			(TUint32)R(b + 0x110), (TUint32)R(b + 0x114), (TUint32)R(b + 0x118), (TUint32)R(b + 0x120),
			(TUint32)R(b + 0x124), (TUint32)R(b + 0x128), (TUint32)R(b + EMultiRect), (TUint32)R(b + 0x60),
			(TUint32)R(b + 0x64), (TUint32)R(b + 0x68), (TUint32)R(b + 0x6c), (TUint32)R(b + 0x134), (TUint32)R(b + 0x130));
		}
	// the VIG pipes' own blocks: QSEED3 (+0xa00: version, op mode, then sizes at +0xa40..), the 10-bit CSC (+0x1a00)
	for (TInt k = 0; k < 2; ++k)
		{
		TUint32 v = k ? KVig1 : KVig0;
		A64Mon_Say("vig%d scaler: ver %08x op %08x steps %08x %08x %08x %08x preload %08x; src %08x uv %08x dst %08x"
			" src1 %08x", k, (TUint32)R(v + 0xa00), (TUint32)R(v + 0xa04), (TUint32)R(v + 0xa10), (TUint32)R(v + 0xa14),
			(TUint32)R(v + 0xa18), (TUint32)R(v + 0xa1c), (TUint32)R(v + 0xa20), (TUint32)R(v + 0xa40),
			(TUint32)R(v + 0xa44), (TUint32)R(v + 0xa48), (TUint32)R(v + ESrc1));
		A64Mon_Say("vig%d csc: op %08x %08x %08x %08x %08x %08x %08x %08x", k, (TUint32)R(v + 0x1a00),
			(TUint32)R(v + 0x1a04), (TUint32)R(v + 0x1a08), (TUint32)R(v + 0x1a0c), (TUint32)R(v + 0x1a10),
			(TUint32)R(v + 0x1a14), (TUint32)R(v + 0x1a18), (TUint32)R(v + 0x1a1c));
		}
	A64Mon_Say("lm0: op %08x out %08x border %08x %08x; stage 1-4 op/alpha %08x/%08x %08x/%08x %08x/%08x %08x/%08x;"
		" ctl0 layer %08x ext %08x ext2 %08x", (TUint32)R(KLm0), (TUint32)R(KLm0 + 4), (TUint32)R(KLm0 + 8),
		(TUint32)R(KLm0 + 0x10), (TUint32)R(KLm0 + 0x20), (TUint32)R(KLm0 + 0x24), (TUint32)R(KLm0 + 0x38),
		(TUint32)R(KLm0 + 0x3c), (TUint32)R(KLm0 + 0x50), (TUint32)R(KLm0 + 0x54), (TUint32)R(KLm0 + 0x68),
		(TUint32)R(KLm0 + 0x6c), (TUint32)Ctl(0, ELayerLm0), (TUint32)Ctl(0, ELayerExtLm0), (TUint32)Ctl(0, 0x70));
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
	A64Mon_Say("dma0 src0 %08x size %08x at %08x; dma1 src0 %08x size %08x at %08x; dma2 src0 %08x size %08x at %08x;"
		" ctl0 ext2 lm0 %08x", (TUint32)R(KDma0 + ESrc0), (TUint32)R(KDma0 + ESrcSize), (TUint32)R(KDma0 + EOutXy),
		(TUint32)R(KDma1 + ESrc0), (TUint32)R(KDma1 + ESrcSize), (TUint32)R(KDma1 + EOutXy), (TUint32)R(KDma2 + ESrc0),
		(TUint32)R(KDma2 + ESrcSize), (TUint32)R(KDma2 + EOutXy), (TUint32)Ctl(0, ELayerExt2Lm0));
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
	DumpPipes();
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

// LM_0's and INTF_1's MISR over one frame, twice in a row (aLm[0] == aLm[1]: a still picture). INTF_1 reads 0 in
// command mode (its timing engine is off)
static TInt MisrRead(TUint32* aLm, TUint32* aIntf, TInt& aFrames)
	{
	R(KLm0 + ELmMisrCtrl) = KMisrClear;
	R(KIntf1 + EIntfMisrCtrl) = KMisrClear;
	R(KLm0 + ELmMisrCtrl) = KMisrRun;
	R(KIntf1 + EIntfMisrCtrl) = KMisrRun | 1u << 24;			// INTF input select 1 (Linux's encoder MISR)
	TInt frames = 0, r = KErrNone;
	while (r == KErrNone && frames < 6)						// the frame that was running when it started is partial
		if ((r = NextPpDone()) == KErrNone && ++frames >= 2 && (R(KLm0 + ELmMisrCtrl) & KMisrDone))
			break;
	aLm[0] = R(KLm0 + ELmMisrSig), aIntf[0] = R(KIntf1 + EIntfMisrSig);
	if (r == KErrNone)
		r = NextPpDone();
	aLm[1] = R(KLm0 + ELmMisrSig), aIntf[1] = R(KIntf1 + EIntfMisrSig);
	aFrames = frames;
	return r;
	}

static void Misr()
	{
	TUint32 lm[2], in[2];
	TInt frames = 0, r = MisrRead(lm, in, frames);
	TUint32 lm1 = lm[0], lm2 = lm[1], in1 = in[0], in2 = in[1];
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

// ---- DP2: the frame interrupt and the NeoDisplay LDD's hardware

const TInt KSources = 4;										// PP_0's frame interrupts, in INTR bit order
static const TUint32 KSource[KSources] = { KPpDone, KRdPtr, KWrPtr, KArDone };
static const char* const KSourceName[KSources] = { "pp_done", "rd_ptr", "wr_ptr", "ar_done" };
struct SIrqStats { TUint32 iCount[KSources], iMin[KSources], iMax[KSources], iPhase[KSources]; TUint64 iLast[KSources]; };
static SIrqStats Stats;										// for "dpu irq" (Probing)
static TBool Bound, Probing, Driven;							// Driven: VIG0 shows an LDD buffer, not the splash
static TInt IrqUsers;										// NeoDisplayHw_Vsync on: the channel, vsynctest, dpu irq
static TUint32 VsyncBit = KPpDone;							// the LDD's frame boundary
static TUint32 Irqs, Frames, Underruns, Foreign;			// Foreign: SPI 83 with no enabled DPU bit set (in a row)
static TBool Masked;

static void SetEnables()										// thread context; IrqUsers > 0: the line is bound
	{
	TUint32 en = IrqUsers ? VsyncBit | KUnderrun | (Probing ? KPpDone | KRdPtr | KWrPtr | KArDone : 0) : 0;
	R(KTop + EIntrClear) = en & ~R(KTop + EIntrEn);				// stale status from before (ABL leaves bits pending)
	R(KTop + EIntrEn) = en;
	}

static void Isr(TAny*)
	{
	TUint32 st = R(KTop + EIntrStatus) & R(KTop + EIntrEn);
	if (!st)
		{
		if (++Foreign >= 1000 && !Masked)						// something else in MDSS (DSI) holds the line: stop
			{
			A64_MaskSpi(KIntId, ETrue);
			Masked = ETrue;
			}
		return;
		}
	Foreign = 0;
	R(KTop + EIntrClear) = st;
	TUint64 ts = NKern::Timestamp();
	++Irqs;
	Underruns += !!(st & KUnderrun);
	if (Probing)
		for (TInt k = 0; k < KSources; ++k)
			if (st & KSource[k])
				{
				TUint32 d = Stats.iCount[k] ? (TUint32)(ts - Stats.iLast[k]) : 0;
				if (Stats.iCount[k]++)
					{
					Stats.iMin[k] = Stats.iCount[k] > 2 ? Min(Stats.iMin[k], d) : d;
					Stats.iMax[k] = Max(Stats.iMax[k], d);
					}
				if (k && Stats.iCount[0])						// how long after the last pp_done
					Stats.iPhase[k] += (TUint32)(ts - Stats.iLast[0]);
				Stats.iLast[k] = ts;
				}
	if (st & VsyncBit)
		{
		++Frames;
		NeoDisplay_Frame(ts, !(Ctl(0, EFlush) & KFlushVig0));
		}
	}

TInt NeoDisplayHw_Info(TNeoDisplayHwInfo& aInfo)
	{
	if (Pipeline() != KErrNone || R(KVig0 + ESrcSize) != ((TUint32)KH << 16 | KW))
		return KErrNotReady;									// not ABL's pipeline: nothing to drive
	aInfo.iWidth = KW, aInfo.iHeight = KH, aInfo.iRefreshMilliHz = 60000;
	// Queue: NeoDisplayHw_Planes only writes registers, so the LDD may arm a queued stack from Isr at pp_done, about
	// 3 ms before the next latch (rd_ptr/TE; Pixel: rd_ptr 3035 us after pp_done)
	// DP5: a video plane (NV12 and/or scaled) on VIG1
	aInfo.iCaps = KNeoDisplayCapVsyncIrq | KNeoDisplayCapScanout | KNeoDisplayCapPlanes | KNeoDisplayCapQueue |
		KNeoDisplayCapVideo;
	return KErrNone;
	}

TInt NeoDisplayHw_Vsync(TBool aOn)							// thread context; counted
	{
	if (aOn && !Bound)
		{
		TInt r = A64_BindSpi(KIntId, Isr, NULL);
		if (r != KErrNone)
			return r;
		Bound = ETrue;
		}
	IrqUsers = Max(IrqUsers + (aOn ? 1 : -1), 0);
	if (aOn && Masked)
		{
		Masked = EFalse, Foreign = 0;
		A64_MaskSpi(KIntId, EFalse);
		}
	SetEnables();
	return KErrNone;
	}

void NeoDisplayHw_Present(TPhysAddr aPhys, TLinAddr, TUint32 aStride, const TNeoDisplayRect&)
	{
	TUint32 st = R(KVig0 + EStride0);
	if ((st & 0xffff) != aStride)
		R(KVig0 + EStride0) = (st & 0xffff0000) | aStride;
	R(KVig0 + ESrc0) = aPhys;
	Ctl(0, EFlush) = KFlushVig0;
	Driven = ETrue;
	}

static TUint32 UnstackPlanes();

TInt NeoDisplayHw_Restore()									// the splash back; KErrNone once it latched
	{
	if (!Driven)
		return KErrNone;
	TUint32 mask = UnstackPlanes();								// DP4: ABL's mixer back if the channel stacked planes
	NeoDisplayHw_Present(KSplash, 0, KStride, TNeoDisplayRect());
	Ctl(0, EFlush) = mask | KFlushVig0;
	TUint32 t0 = NKern::TickCount();
	while (Ctl(0, EFlush) & (mask | KFlushVig0))
		{
		if (NKern::TickCount() - t0 > (TUint32)NKern::TimerTicks(100))
			return KErrTimedOut;
		NKern::Sleep(1);
		}
	Driven = EFalse;
	return KErrNone;
	}

// ---- DP3: planes (NeoDisplayHw_Commit). Bottom to top on VIG0, DMA2, DMA1, DMA0 at LM_0 blend stages 1..4: the
// stage order differs from the pipes' order, so planetest shows that the CTL's stage fields set z. Like a flip, the
// registers are written and one CTL_FLUSH (every pipe, LM_0, the CTL) arms them for the next frame. ABL's CTL_0, LM_0
// and VIG0 registers are saved at the first commit and written back by NeoDisplayHw_Commit(NULL, 0).
// VIG0 must show a full-screen crop 1:1 (its scaler stays as ABL set it for 1080x2160). DP5: a video plane (NV12, or
// scaled) goes on VIG1, whose QSEED3 and CSC we program (VideoPipe); the other planes take the next of Order's pipes.
const TInt KPipes = 4;										// planes per stack (Order's pipes)
enum { EVig0, EDma0, EDma1, EDma2, EVig1 };					// pipe ids
static const TUint32 KPipe[KPipes + 1] = { KVig0, KDma0, KDma1, KDma2, KVig1 };
static const TUint32 KPipeFlush[KPipes + 1] = { 1u << 0, 1u << 11, 1u << 12, 1u << 24, 1u << 1 };
static TUint8 Order[KPipes] = { EVig0, EDma2, EDma1, EDma0 };	// plane i -> pipe; "dpu planetest steps" permutes it
static TInt LmOp = -1;										// >= 0: LM_OP_MODE's low bits for the planes (steps)
// VIG0's 10-bit CSC op mode (+0x1a00: bit 0 enable, bit 1 source is YUV). ABL leaves 0x2 (source-YUV without enable),
// which changes RGB pixels on VIG0 (Pixel, colors: VIG0's black MISR != 0, red = black); Linux writes 0 for RGB
const TUint32 KVigCsc = KVig0 + 0x1a00;
static TInt VigCsc = 0;										// < 0: ABL's ("dpu planetest colors" compares)
const TUint32 KFlushPlanes = 1u << 0 | 1u << 1 | 1u << 24 | 1u << 12 | 1u << 11 | 1u << 6 | 1u << 17;	// every pipe + LM_0, CTL
const TUint32 KBorderOut = 1u << 24;							// CTL_LAYER: the border colour (black) under stage 1
static const TUint16 KBlend[KPipes] = { 0x20, 0x38, 0x50, 0x68 };	// LM_0 stages 1..4: BLEND_OP, +4 CONST_ALPHA
enum { EFgPixel = 2, EFgMod = 1 << 3, EFgInvMod = 1 << 4, EBgConst = 1 << 8, EBgFgPixel = 2 << 8, EBgInv = 1 << 10,
	EBgMod = 1 << 11, EBgInvMod = 1 << 12 };					// BLEND_OP
const TUint32 KFormatXrgb = 0x000236ff, KFormatArgb = 0x000237ff, KUnpackArgb = 0x03020001, KPeOverride = 1u << 31;
static const TUint16 KVigSaved[] = { ESrcSize, ESrcXy, EOutSize, EOutXy, ESrc0, EStride0, EFormat, EUnpack, EOpMode,
	EPixExtC0, EPixExtC0 + 4, EPixExtC0 + 8, EPixExtC1C2, EPixExtC1C2 + 4, EPixExtC1C2 + 8, EPixExtC3, EPixExtC3 + 4,
	EPixExtC3 + 8, EMultiRect };
const TInt KVigSavedN = sizeof(KVigSaved) / sizeof(KVigSaved[0]);
struct SAbl { TBool iSaved; TUint32 iLayer, iExt, iExt2, iExt3, iLmOp, iCsc, iBlend[KPipes][2], iVig[KVigSavedN]; };
static SAbl Abl;
static TBool CommitKick;										// "dpu planetest kick": the command-mode commit

static void Pipe(TUint32 aBase, const TNeoDisplayHwPlane& aP)
	{
	TUint32 size = (TUint32)aP.iSrc.iHeight << 16 | aP.iSrc.iWidth;
	R(aBase + ESrc0) = aP.iPhys;
	R(aBase + EStride0) = aP.iStride;
	R(aBase + ESrcXy) = (TUint32)aP.iSrc.iY << 16 | aP.iSrc.iX;
	R(aBase + ESrcSize) = size;
	R(aBase + EOutSize) = size;									// no scaling
	R(aBase + EOutXy) = (TUint32)aP.iY << 16 | aP.iX;
	R(aBase + EFormat) = aP.iFormat == KNeoDisplayFormatArgb8888 ? KFormatArgb : KFormatXrgb;
	R(aBase + EUnpack) = KUnpackArgb;
	R(aBase + EOpMode) = KPeOverride;							// as Linux: pixel extension from the registers below
	R(aBase + EMultiRect) = 0;									// one rectangle per pipe
	for (TUint32 c = EPixExtC0; c <= EPixExtC3; c += 0x10)		// C0, C1C2, C3: no extension, the crop's size
		R(aBase + c) = 0, R(aBase + c + 4) = 0, R(aBase + c + 8) = size;
	}

// Linux's blend ops (dpu_crtc.c): opaque formats blend by the plane alpha; ARGB by coverage or premultiplied
static void Blend(TInt aStage, const TNeoDisplayHwPlane& aP)
	{
	TUint32 a = aP.iAlpha, op, bg;
	if (aP.iFormat != KNeoDisplayFormatArgb8888)
		op = EBgConst, bg = 255 - a;
	else
		{
		op = EBgFgPixel | (aP.iFlags & KNeoDisplayPlanePremultiplied ? 0 : EFgPixel);
		if (a == 255)
			op |= EBgInv, bg = 0;
		else
			op |= EBgMod | EBgInvMod | (aP.iFlags & KNeoDisplayPlanePremultiplied ? 0 : EFgMod | EFgInvMod), bg = a;
		}
	R(KLm0 + KBlend[aStage]) = op;
	R(KLm0 + KBlend[aStage] + 4) = a << 16 | bg;
	}

struct SCommit { const TNeoDisplayHwPlane* iPlanes; TInt iCount; };

// DP5: a plane VIG1 takes (YUV, or a size on screen other than its crop's)
static TBool IsVideo(const TNeoDisplayHwPlane& aP)
	{
	return aP.iFormat == KNeoDisplayFormatNv12 || (aP.iDstWidth && aP.iDstWidth != aP.iSrc.iWidth) ||
		(aP.iDstHeight && aP.iDstHeight != aP.iSrc.iHeight);
	}

// each plane's pipe: plane 0 on VIG0, a video plane on VIG1, the rest on Order's next pipes
static void Assign(const TNeoDisplayHwPlane* aPlanes, TInt aCount, TUint8* aPipe)
	{
	for (TInt i = 0, k = 0; i < aCount; ++i)
		aPipe[i] = i && IsVideo(aPlanes[i]) ? (TUint8)EVig1 : Order[k++];
	}

// QSEED3 (v1.3, +0xa00) and the 10-bit CSC (+0x1a00), from Linux's dpu_hw_util.c dpu_hw_setup_scaler3 and
// dpu_hw_csc_setup with dpu_plane.c's defaults: bilinear, no LUTs, no detail enhancer, initial phases 0
enum { EQsOp = 0xa04, EQsStepYH = 0xa10, EQsStepYV = 0xa14, EQsStepUvH = 0xa18, EQsStepUvV = 0xa1c, EQsPreload = 0xa20,
	EQsSrcY = 0xa40, EQsSrcUv = 0xa44, EQsDst = 0xa48, EQsInitYH = 0xa90, ECscOp = 0x1a00, ECscMatrix = 0x1a04 };
const TUint32 KFormatNv12 = 0x0192923f, KUnpackNv12 = 0x0201;	// pseudo-planar 4:2:0, CSC on; Cb then Cr
const TUint32 KQsPreload = 0x03040304;						// Linux's QSEED3 defaults: 4 horizontal, 3 vertical
// S15.16 YUV -> RGB, limited range (rows R, G, B; columns Y, Cb, Cr): Linux's dpu_csc10_YUV2RGB_601L and its BT.709
// counterpart (our numbers: 1.164, 1.793; -0.213, -0.533; 2.112, as Files' yuv.rs)
static const TUint32 KCsc601[9] = { 0x00012A00, 0, 0x00019880, 0x00012A00, 0xFFFF9B80, 0xFFFF3000, 0x00012A00,
	0x00020480, 0 };
static const TUint32 KCsc709[9] = { 0x00012A00, 0, 0x0001CB00, 0x00012A00, 0xFFFFC980, 0xFFFF7780, 0x00012A00,
	0x00021D00, 0 };

static void VideoPipe(TUint32 aBase, const TNeoDisplayHwPlane& aP)
	{
	TBool nv12 = aP.iFormat == KNeoDisplayFormatNv12;
	TUint32 sw = aP.iSrc.iWidth, sh = aP.iSrc.iHeight, dw = aP.iDstWidth ? aP.iDstWidth : sw;
	TUint32 dh = aP.iDstHeight ? aP.iDstHeight : sh, sub = nv12 ? 2 : 1;
	TUint32 src = sh << 16 | sw, uv = (sh / sub) << 16 | (sw / sub);
	R(aBase + ESrc0) = aP.iPhys;
	R(aBase + ESrc1) = aP.iPhysUv;
	R(aBase + EStride0) = nv12 ? aP.iStride << 16 | aP.iStride : aP.iStride;
	R(aBase + ESrcXy) = (TUint32)aP.iSrc.iY << 16 | aP.iSrc.iX;
	R(aBase + ESrcSize) = src;
	R(aBase + EOutSize) = dh << 16 | dw;
	R(aBase + EOutXy) = (TUint32)aP.iY << 16 | aP.iX;
	R(aBase + EFormat) = nv12 ? KFormatNv12 : KFormatXrgb;
	R(aBase + EUnpack) = nv12 ? KUnpackNv12 : KUnpackArgb;
	R(aBase + EOpMode) = KPeOverride;
	R(aBase + EMultiRect) = 0;
	// pixel extension "none" (dpu_plane.c with QSEED3): each component's crop size, chroma's halved for 4:2:0
	R(aBase + EPixExtC0) = 0, R(aBase + EPixExtC0 + 4) = 0, R(aBase + EPixExtC0 + 8) = src;
	R(aBase + EPixExtC1C2) = 0, R(aBase + EPixExtC1C2 + 4) = 0, R(aBase + EPixExtC1C2 + 8) = uv;
	R(aBase + EPixExtC3) = 0, R(aBase + EPixExtC3 + 4) = 0, R(aBase + EPixExtC3 + 8) = src;
	TUint32 op = 1u << 14;										// 8-bit source (not DX)
	if (nv12 || sw != dw || sh != dh)
		{
		TUint32 yh = (TUint32)(((TUint64)1 << 21) * sw / dw), yv = (TUint32)(((TUint64)1 << 21) * sh / dh);
		R(aBase + EQsStepYH) = yh & 0xffffff, R(aBase + EQsStepYV) = yv & 0xffffff;
		R(aBase + EQsStepUvH) = (yh / sub) & 0xffffff, R(aBase + EQsStepUvV) = (yv / sub) & 0xffffff;
		for (TUint32 k = 0; k < 4; ++k)							// Y_H, Y_V, UV_H, UV_V initial phases
			R(aBase + EQsInitYH + 4 * k) = 0;
		R(aBase + EQsPreload) = KQsPreload;
		R(aBase + EQsSrcY) = sh << 16 | sw;
		R(aBase + EQsSrcUv) = (sh / sub) << 16 | (sw / sub);
		R(aBase + EQsDst) = dh << 16 | dw;
		// enable, Y/RGB bilinear (3 << 16), blend (bit 31); YUV: bit 12 + UV bilinear (3 << 24)
		op |= 1u | 3u << 16 | 1u << 31 | (nv12 ? 1u << 12 | 3u << 24 : 0);
		}
	R(aBase + EQsOp) = op;
	if (nv12)
		{
		const TUint32* m = aP.iFlags & KNeoDisplayPlaneBt709 ? KCsc709 : KCsc601;
		for (TInt k = 0; k < 4; ++k)							// S15.16 -> S4.9, two per register
			R(aBase + ECscMatrix + 4 * k) = (m[2 * k] >> 7 & 0x1fff) | (m[2 * k + 1] >> 7 & 0x1fff) << 16;
		R(aBase + ECscMatrix + 0x10) = m[8] >> 7 & 0x1fff;
		static const TUint32 KClamp[6] = { 0x40 << 16 | 0x3ac, 0x40 << 16 | 0x3c0, 0x40 << 16 | 0x3c0,	// pre, 10-bit
			0x3ff, 0x3ff, 0x3ff };									// post
		for (TInt k = 0; k < 6; ++k)
			R(aBase + ECscMatrix + 0x14 + 4 * k) = KClamp[k];
		static const TUint32 KBias[6] = { 0xffc0, 0xfe00, 0xfe00, 0, 0, 0 };	// pre: -64, -512, -512; post: 0
		for (TInt k = 0; k < 6; ++k)
			R(aBase + ECscMatrix + 0x2c + 4 * k) = KBias[k];
		}
	R(aBase + ECscOp) = nv12 ? 3 : 0;							// enable, source is YUV
	}

static void ProgramPlanes(TAny* aArg)
	{
	const SCommit& c = *(const SCommit*)aArg;
	if (!c.iCount)												// ABL's single plane back
		{
		for (TInt k = 0; k < KVigSavedN; ++k)
			R(KVig0 + KVigSaved[k]) = Abl.iVig[k];
		for (TInt k = 0; k < KPipes; ++k)
			R(KLm0 + KBlend[k]) = Abl.iBlend[k][0], R(KLm0 + KBlend[k] + 4) = Abl.iBlend[k][1];
		Ctl(0, ELayerLm0) = Abl.iLayer, Ctl(0, ELayerExtLm0) = Abl.iExt;
		Ctl(0, ELayerExt2Lm0) = Abl.iExt2, Ctl(0, ELayerExt3Lm0) = Abl.iExt3;
		R(KLm0 + ELmOpMode) = Abl.iLmOp;
		R(KVigCsc) = Abl.iCsc;
		return;
		}
	TUint32 layer = KBorderOut, ext2 = 0;
	TUint8 pipe[KPipes];
	Assign(c.iPlanes, c.iCount, pipe);
	for (TInt i = 0; i < c.iCount; ++i)
		{
		if (pipe[i] == EVig1)
			VideoPipe(KVig1, c.iPlanes[i]);
		else
			Pipe(KPipe[pipe[i]], c.iPlanes[i]);
		Blend(i, c.iPlanes[i]);
		TUint32 v = i + 2;										// stage i + 1; a field holds stage + 1 (1: the base)
		switch (pipe[i])
			{
		case EVig0: layer |= v; break;						// VIG0 bits 0-2
		case EVig1: layer |= v << 3; break;					// VIG1 bits 3-5
		case EDma0: layer |= v << 18; break;					// DMA0 bits 18-20
		case EDma1: layer |= v << 21; break;					// DMA1 bits 21-23
		default: ext2 |= v; break;							// DMA2: CTL_LAYER_EXT2 bits 0-3
			}
		}
	R(KLm0 + ELmOpMode) = LmOp < 0 ? Abl.iLmOp : (Abl.iLmOp & 0xc0000000) | (TUint32)LmOp;
	R(KVigCsc) = VigCsc < 0 ? Abl.iCsc : (TUint32)VigCsc;		// plane 0 is always VIG0, and RGB
	Ctl(0, ELayerLm0) = layer, Ctl(0, ELayerExtLm0) = 0, Ctl(0, ELayerExt2Lm0) = ext2, Ctl(0, ELayerExt3Lm0) = 0;
	}

static TBool Valid(const TNeoDisplayHwPlane& aP, TInt aIndex)
	{
	const TNeoDisplayRect& s = aP.iSrc;
	TBool nv12 = aP.iFormat == KNeoDisplayFormatNv12;
	TInt dw = aP.iDstWidth ? aP.iDstWidth : s.iWidth, dh = aP.iDstHeight ? aP.iDstHeight : s.iHeight;
	if ((aP.iFormat != KNeoDisplayFormatXrgb8888 && aP.iFormat != KNeoDisplayFormatArgb8888 && !nv12) ||
		aP.iAlpha > 255 || (aP.iStride & 3) || aP.iStride > 0xffff ||
		!NeoDisplay_Fits(s.iX, s.iWidth, aP.iStride / (nv12 ? 1 : 4)) || !NeoDisplay_Fits(s.iY, s.iHeight, 0xffff) ||
		!NeoDisplay_Fits(aP.iX, dw, KW) || !NeoDisplay_Fits(aP.iY, dh, KH))
		return EFalse;
	// DP5: VIG1 scales 1/4 .. 20 (Linux's catalog: max_downscale 4, max_upscale 20) and takes 2560-pixel lines; opaque
	// only (VideoPipe fetches XRGB, Blend would read ARGB's per-pixel alpha). Sizes are bounded above: no overflow
	if (IsVideo(aP) && (!aIndex || aP.iFormat == KNeoDisplayFormatArgb8888 || s.iWidth > 2560 || s.iWidth > 4 * dw ||
			s.iHeight > 4 * dh || dw > 20 * s.iWidth ||
			dh > 20 * s.iHeight || (nv12 && ((s.iX | s.iY | s.iWidth | s.iHeight) & 1))))
		return EFalse;
	return aIndex || (s.iWidth == KW && s.iHeight == KH && aP.iX == 0 && aP.iY == 0);	// VIG0: the whole screen
	}

static TInt ValidStack(const TNeoDisplayHwPlane* aPlanes, TInt aCount)
	{
	TInt videos = 0;
	for (TInt i = 0; i < aCount; ++i)
		{
		if (!Valid(aPlanes[i], i))
			return KErrArgument;
		videos += i && IsVideo(aPlanes[i]);
		}
	return videos > 1 ? KErrArgument : KErrNone;				// one VIG1
	}

static void SaveAbl()											// ABL's mixer, once, before the first stack
	{
	if (Abl.iSaved)
		return;
	Abl.iLayer = Ctl(0, ELayerLm0), Abl.iExt = Ctl(0, ELayerExtLm0);
	Abl.iExt2 = Ctl(0, ELayerExt2Lm0), Abl.iExt3 = Ctl(0, ELayerExt3Lm0), Abl.iLmOp = R(KLm0 + ELmOpMode);
	Abl.iCsc = R(KVigCsc);
	for (TInt k = 0; k < KPipes; ++k)
		Abl.iBlend[k][0] = R(KLm0 + KBlend[k]), Abl.iBlend[k][1] = R(KLm0 + KBlend[k] + 4);
	for (TInt k = 0; k < KVigSavedN; ++k)
		Abl.iVig[k] = R(KVig0 + KVigSaved[k]);
	Abl.iSaved = ETrue;
	}

// flush LM_0, the CTL and only the pipes a stack of aCount planes uses (VIG0 for ABL's setup): a pipe dropped from the
// mixer never takes its flush bit, which then blocks every later commit (Pixel: FLUSH stuck at the DMA bits)
static TUint32 FlushMask(const TNeoDisplayHwPlane* aPlanes, TInt aCount)
	{
	TUint32 mask = 1u << 6 | 1u << 17 | KPipeFlush[EVig0];
	TUint8 pipe[KPipes];
	Assign(aPlanes, aCount, pipe);
	for (TInt i = 1; i < aCount; ++i)
		mask |= KPipeFlush[pipe[i]];
	return mask;
	}

TInt NeoDisplayHw_Check(const TNeoDisplayHwPlane* aPlanes, TInt aCount)
	{
	return aCount < 1 || aCount > KPipes ? KErrArgument : ValidStack(aPlanes, aCount);
	}

// DP4: the LDD's stack, armed for the next autorefresh frame like a Present (no wait: NeoDisplay_Frame reports the
// latch by VIG0's flush bit, which every stack sets). The LDD allows one in flight, so no flush is pending here.
// Thread context with the LDD's lock, or Isr (a queued stack, KNeoDisplayCapQueue): register writes only, no prints
TInt NeoDisplayHw_Planes(const TNeoDisplayHwPlane* aPlanes, TInt aCount)
	{
	if (Pipeline() != KErrNone)
		return KErrNotReady;
	if (aCount < 1 || aCount > KPipes || ValidStack(aPlanes, aCount) != KErrNone)
		return KErrArgument;
	SaveAbl();
	SCommit c = { aPlanes, aCount };
	ProgramPlanes(&c);
	Ctl(0, EFlush) = FlushMask(aPlanes, aCount);
	Driven = ETrue;
	return KErrNone;
	}

// the channel is going: ABL's mixer, CTL layers and VIG0 back (Restore then points VIG0 at the splash and flushes
// the mask returned); 0 if the channel never stacked planes
static TUint32 UnstackPlanes()
	{
	if (!Abl.iSaved)
		return 0;
	SCommit c = { NULL, 0 };
	ProgramPlanes(&c);
	Abl.iSaved = EFalse;
	return FlushMask(NULL, 0);
	}

TInt NeoDisplayHw_Commit(const TNeoDisplayHwPlane* aPlanes, TInt aCount)
	{
	if (Pipeline() != KErrNone || IrqUsers || Driven)			// not ABL's pipeline, or the LDD's channel drives it
		return KErrNotReady;
	if (aCount < 0 || aCount > KPipes || (!aCount && !Abl.iSaved))
		return aCount ? KErrArgument : KErrNone;
	if (ValidStack(aPlanes, aCount) != KErrNone)
		return KErrArgument;
	SFlip f = { 0, 0, 0, 0 };
	if ((Ctl(0, EFlush) & KFlushPlanes) && WaitLatch(KFlushPlanes, f) != KErrNone)	// an earlier flush still pending
		return KErrTimedOut;
	SaveAbl();
	TUint32 mask = FlushMask(aPlanes, aCount);
	R(KTop + EIntrClear) = KUnderrun;							// Signature reports an underrun since this commit
	SCommit c = { aPlanes, aCount };
	TInt r = Latch(ProgramPlanes, &c, CommitKick, mask, f);
	TInt ar = ArOn();											// after a kick (else nothing to do)
	if (r == KErrNone && ar < 0)
		r = ar;
	if (r == KErrNone && !aCount)
		Abl.iSaved = EFalse;
	return r;
	}

TInt NeoDisplayHw_Signature(TUint32* aSig)						// LM_0's MISR, twice; underrun and VBIF errors
	{
	if (IrqUsers)
		return KErrInUse;										// the interrupt would clear the pp_done it polls
	TUint32 intf[2];
	TInt frames = 0, r = MisrRead(aSig, intf, frames);
	aSig[2] = (R(KTop + EIntrStatus) & KUnderrun ? 1 : 0) | (R(KVbif + EXinPndErr) ? 2 : 0) |
		(R(KLm0 + ELmMisrCtrl) & KMisrDone ? 0 : 8) |
		(R(KVbif + EXinSrcErr) ? 4 : 0);
	return r;
	}

TInt NeoDisplayHw_Option(TInt aKey, TInt aValue)
	{
	switch (aKey)
		{
	case KNeoDisplayOptInfo:
		return (TInt)(R(KLm0 + ELmOpMode) & 0x7fffffff);
	case KNeoDisplayOptPipes:									// nibble i: plane i's pipe (0 VIG0, 1-3 DMA0-2); 0 = default
		{
		TUint32 v = aValue ? (TUint32)aValue : 0x1230, seen = 0;
		for (TInt i = 0; i < KPipes; ++i)
			seen |= 1u << ((v >> 4 * i) & 0xf);
		if ((v & 0xf) != EVig0 || seen != 0xf || v >> 16)
			return KErrArgument;
		for (TInt i = 0; i < KPipes; ++i)
			Order[i] = (TUint8)((v >> 4 * i) & 0xf);
		return KErrNone;
		}
	case KNeoDisplayOptLmOp:
		LmOp = aValue < 0 ? -1 : aValue & 0x7ff;
		return KErrNone;
	case KNeoDisplayOptVigCsc:
		VigCsc = aValue < 0 ? -1 : aValue & 3;
		return KErrNone;
	case KNeoDisplayOptDump:
		DumpPipes();
		return KErrNone;
	default:
		return KErrNotSupported;
		}
	}

static void IrqProbe(TInt aArgc, const TPtrC8* aArg, const TUint64* aNum)
	{
	if (aArgc >= 4 && Eq(aArg[2], "src"))
		{
		TInt bit = (TInt)aNum[3];
		if (bit != 8 && bit != 12 && bit != 16 && bit != 20)
			{
			A64Mon_Say("dpu irq src: 8 (pp_done), 12 (rd_ptr), 16 (wr_ptr) or 20 (autorefresh done)");
			return;
			}
		VsyncBit = 1u << bit;
		SetEnables();
		A64Mon_Say("dpu irq: the frame boundary is now INTR bit %d", bit);
		return;
		}
	memclr(&Stats, sizeof(Stats));
	TUint32 irqs0 = Irqs, und0 = Underruns;
	Probing = ETrue;
	TInt r = NeoDisplayHw_Vsync(ETrue);
	TUint32 t0 = NKern::FastCounter();
	NKern::Sleep(NKern::TimerTicks(1000));
	TUint32 us = Elapsed(t0);
	Probing = EFalse;
	if (r == KErrNone)
		NeoDisplayHw_Vsync(EFalse);
	SIrqStats s = Stats;
	A64Mon_Say("dpu irq: %d (bind), %d interrupts in %d ms, underruns %d, foreign %d%s; rd_ptr line %d wr_ptr line %d;"
		" frame boundary = bit %d", r, Irqs - irqs0, us / 1000, Underruns - und0, Foreign, Masked ? " (MASKED)" : "",
		(TInt)R(KPp0 + ERdPtrIrq), (TInt)R(KPp0 + EWrPtrIrq), __builtin_ctz(VsyncBit));
	TUint32 f = NKern::TimestampFrequency();
	for (TInt k = 0; k < KSources; ++k)
		A64Mon_Say("  %s (bit %d): %d (%d.%d/s); interval us min %d max %d; avg %d us after pp_done", KSourceName[k],
			__builtin_ctz(KSource[k]), s.iCount[k], (TInt)((TUint64)s.iCount[k] * 10000000 / us / 10),
			(TInt)((TUint64)s.iCount[k] * 10000000 / us % 10), (TInt)((TUint64)s.iMin[k] * 1000000 / f),
			(TInt)((TUint64)s.iMax[k] * 1000000 / f), k && s.iCount[k] ? (TInt)((TUint64)s.iPhase[k] / s.iCount[k] * 1000000 / f) : 0);
	}

void Dpu_Monitor(TInt aArgc, const TPtrC8* aArg, const TUint64* aNum)
	{
	if (aArgc < 2)
		{
		Status();
		A64Mon_Say("dpu irq: users %d, enabled %08x, bound %d%s; %d interrupts, %d frames (bit %d), %d underruns;"
			" VIG0 %s", IrqUsers, (TUint32)R(KTop + EIntrEn), Bound, Masked ? " MASKED (foreign)" : "", Irqs, Frames,
			__builtin_ctz(VsyncBit), Underruns, Driven ? "driven by NeoDisplay" : "the splash or DP1's");
		NeoDisplay_Monitor(aArgc, aArg, aNum);
		return;
		}
	if (Pipeline() != KErrNone)
		{
		A64Mon_Say("dpu: CTL_0 top %08x layer %08x is not ABL's pipeline; refusing", (TUint32)Ctl(0, ETop),
			(TUint32)Ctl(0, ELayerLm0));
		return;
		}
	if (Eq(aArg[1], "irq"))
		IrqProbe(aArgc, aArg, aNum);
	else if (Eq(aArg[1], "pipes"))								// DP5: read-only, also while NeoDisplay drives
		{
		DumpPipes();
		A64Mon_Say("dpu pipes: flush %08x, underruns %d, VBIF errors %08x %08x", (TUint32)Ctl(0, EFlush), Underruns,
			(TUint32)R(KVbif + EXinPndErr), (TUint32)R(KVbif + EXinSrcErr));
		}
	else if (Eq(aArg[1], "vsynctest") || Eq(aArg[1], "presenttest"))
		NeoDisplay_Monitor(aArgc, aArg, aNum);
	else if ((IrqUsers || Driven) && !Eq(aArg[1], "buf"))
		A64Mon_Say("dpu: flip, fliptest and misr poll the interrupt status: refused while the interrupt is on or"
			" NeoDisplay drives VIG0 (dpu: the state)");
	else if (Eq(aArg[1], "buf") && aArgc >= 3)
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
	else if (Eq(aArg[1], "planetest"))
		{
		for (TInt i = 2; i < aArgc; ++i)
			CommitKick |= Eq(aArg[i], "kick");
		NeoDisplay_Monitor(aArgc, aArg, aNum);
		CommitKick = EFalse;
		}
	else
		A64Mon_Say("dpu [irq [src <bit>] | pipes | vsynctest | presenttest [n] | buf <n> | flip <phys> [kick] [mask <hex>]"
			" | misr | fliptest [kick] | planetest [kick] [steps | colors] [secs]]");
	}

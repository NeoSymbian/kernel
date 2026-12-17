// SPDX-License-Identifier: Apache-2.0
//
// qcom_gpucc.cpp -- the GPU's clocks and CX power (docs hardware/gpu.md GX1, "GX0 facts" section 2): GPU_CC
// (DTB clock-controller@5090000, "qcom,sdm845-gpucc") and the GCC branches the GMU and the Adreno SMMU need. GX is not
// here: the GMU firmware powers it (qcom_gmu.cpp).
// Facts (offsets, values, order) from Linux drivers/clk/qcom/{gpucc-sdm845.c,gcc-sdm845.c,gdsc.c} and
// drivers/gpu/drm/msm/adreno/a6xx_gmu.c (a6xx_gmu_resume); the code is ours.
// No bandwidth vote: the GPU has no BCM of its own, and a Bcm_Vote on SH0/MC0 would replace the CPUs' DDR votes (the
// IPA lesson, qcom_ipa.cpp). Bring-up runs on the CPUs' votes; the GPU's own DDR vote needs aggregation (GX6).
// No CX rail vote: the GMU runs at 200 MHz = MIN_SVS (level 48), below the LOW_SVS the CPUs and display keep.
// shortcut: no power-down path (GX1 powers up once per boot); the off sequence comes with GX5.
#include <kernel/kern_priv.h>
#include "board.h"
#include "qcom_gpucc.h"
#include "a64_device.h"

const TUint32 KGcc = 0x00100000, KGpuCc = 0x05090000;
// GCC: the GPU's config AHB (always on), its MEMNOC port and DDR AXI (voted branches: no reliable status), the GPLL0
// GPU taps' vote register (bit 15 gpll0, bit 16 gpll0 div)
enum { EGccGpuCfgAhb = 0x71004, EGccGpuMemnocGfx = 0x7100c, EGccDdrssGpuAxi = 0x44038, EGccVote1 = 0x52004 };
const TUint32 KGpll0Taps = 1u << 15 | 1u << 16;
// GPU_CC: the GX and CX GDSCs (GX's CFG at +4), CX's hardware status, the GMU RCG and branches
enum { EGxGdsc = 0x100c, ECxGdsc = 0x106c, ECxStatus = 0x1540, EGmuRcg = 0x1120, ECxGmuCbcr = 0x1098,
	ECxoCbcr = 0x109c };
const TUint32 KRcgGmu200 = 6u << 8 | 2;						// CFG: SRC_SEL 6 = GPLL0 div (300 MHz), SRC_DIV 1.5
// GDSCR (gdsc.c): power on, SW collapse, HW control, SW override, the wait fields; CX's CLK_DIS wait is 8
const TUint32 KPwrOn = 1u << 31, KCollapse = 1, KHwCtrl = 2, KSwOverride = 4, KWaits = 0xfff000;
const TUint32 KCxWaits = 2u << 20 | 8u << 16 | 8u << 12;
const TUint32 KClkOff = 1u << 31;

static volatile TUint32& G(TUint32 aOff) { return *(volatile TUint32*)A64_Io(KGcc + aOff); }
static volatile TUint32& C(TUint32 aOff) { return *(volatile TUint32*)A64_Io(KGpuCc + aOff); }

static TBool Wait(volatile TUint32& aReg, TUint32 aMask, TBool aSet)	// up to ~2 ms
	{
	for (TInt i = 0; i < 200; ++i)
		{
		if (!(aReg & aMask) == !aSet)
			return ETrue;
		Kern::NanoWait(10000);
		}
	return EFalse;
	}

static TInt Branch(volatile TUint32& aCbcr, const char* aName)	// enable, then CLK_OFF clear
	{
	aCbcr |= 1;
	if (Wait(aCbcr, KClkOff, EFalse))
		return KErrNone;
	Kern::Printf("[gpucc] clock %s stays off (cbcr %08x)", aName, (TUint32)aCbcr);
	return KErrTimedOut;
	}

// gdsc_init + gdsc_enable for a VOTABLE GDSC whose status is in a gds_hw_ctrl register (bit 31), not CFG bit 16 as
// Venus's: SW control with CX's waits, our vote (SW_COLLAPSE off), 1 us for the controller, then the status
static TInt CxOn()
	{
	C(ECxGdsc) = (C(ECxGdsc) & ~(KHwCtrl | KSwOverride | KWaits)) | KCxWaits;
	C(ECxGdsc) &= ~KCollapse;
	Kern::NanoWait(1000);
	if (!Wait(C(ECxStatus), KPwrOn, ETrue))
		{
		Kern::Printf("[gpucc] cx gdsc: no power-up (gdscr %08x status %08x)", (TUint32)C(ECxGdsc), (TUint32)C(ECxStatus));
		return KErrTimedOut;
		}
	Kern::NanoWait(1000);										// no clock within 400 ns of the memories' power
	return KErrNone;
	}

TInt GpuCc_PowerOn()
	{
	G(EGccVote1) |= KGpll0Taps;									// the GMU RCG's parent (HALT_DELAY: no status)
	Kern::NanoWait(1000);
	if (!(G(EGccGpuCfgAhb) & 1) && Branch(G(EGccGpuCfgAhb), "gcc gpu cfg ahb") != KErrNone)
		return KErrTimedOut;									// CLK_IS_CRITICAL: ABL leaves it on (GX0 reads)
	G(EGccGpuMemnocGfx) |= 1;									// the GMU's memnoc, the SMMU's bus
	G(EGccDdrssGpuAxi) |= 1;									// the GMU's axi
	TInt r = CxOn();
	if (r != KErrNone)
		return r;
	C(ECxGmuCbcr) |= 0xff0;										// probe: wake and sleep delays at their maximum
	C(EGmuRcg + 4) = KRcgGmu200;
	C(EGmuRcg) |= 1;											// UPDATE until it latches
	if (!Wait(C(EGmuRcg), 1, EFalse))
		{
		Kern::Printf("[gpucc] gmu_clk_src won't latch: cmd %08x cfg %08x", (TUint32)C(EGmuRcg), (TUint32)C(EGmuRcg + 4));
		return KErrTimedOut;
		}
	if ((r = Branch(C(ECxGmuCbcr), "cx gmu")) != KErrNone || (r = Branch(C(ECxoCbcr), "cxo")) != KErrNone)
		return r;
	Kern::Printf("[gpucc] cx on: gdscr %08x status %08x; gmu rcg %08x/%08x cbcr %08x cxo %08x; gcc ahb %08x memnoc %08x "
		"axi %08x vote %08x", (TUint32)C(ECxGdsc), (TUint32)C(ECxStatus), (TUint32)C(EGmuRcg), (TUint32)C(EGmuRcg + 4),
		(TUint32)C(ECxGmuCbcr), (TUint32)C(ECxoCbcr), (TUint32)G(EGccGpuCfgAhb), (TUint32)G(EGccGpuMemnocGfx),
		(TUint32)G(EGccDdrssGpuAxi), (TUint32)G(EGccVote1));
	return KErrNone;
	}

TBool GpuCc_CxOn() { return (C(ECxStatus) & KPwrOn) != 0; }

void GpuCc_Report(TDes8& aOut)
	{
	A64Device_Format(aOut, "cx gdscr %08x hw %08x, gx gdscr %08x cfg %08x, gmu cbcr %08x", (TUint32)C(ECxGdsc),
		(TUint32)C(ECxStatus), (TUint32)C(EGxGdsc), (TUint32)C(EGxGdsc + 4), (TUint32)C(ECxGmuCbcr));
	}

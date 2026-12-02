// SPDX-License-Identifier: Apache-2.0
//
// qcom_llcc.cpp -- the SDM845's last-level system cache (DTB qcom,llcc@1100000, "qcom,sdm845-llcc", LLCC v1, 4 banks at
// +0x80000 steps, broadcast at 0x1300000): each client (CPUs, GPU, modem, audio, ...) gets a slice; its attributes
// (capacity, priority, ways) are written through the broadcast base to every bank, and some slices are activated at
// boot. The sdm845 copy of sdm670_assp's (OP10): only the slice table differs. Linux's sdm845_cfg sets skip_llcc_cfg as
// sdm670's does, which skips only the secure DIS_CAP_ALLOC/PCB_ACT writes: ATTR0/ATTR1 and activation still run.
// The slice table is the facts of Linux drivers/soc/qcom/llcc-qcom.c sdm845_data; the sequence _qcom_llcc_cfg_program,
// llcc_update_act_ctrl.
#include <kernel/kern_priv.h>
#include <platform.h>
#include "board.h"
#include "qcom_llcc.h"

const TUint32 KLlcc0 = 0x01100000, KBroadcast = 0x01300000, KBroadcastSize = 0x50000;
const TUint32 KCommonStatus0 = 0x3000c;
const TUint32 KActivate = 1, KDeactivate = 2;

struct SSlice { TUint8 iId; TUint16 iMaxCapKB; TUint8 iPriority, iFixed, iMode; TUint16 iBonus, iRes; TBool iActivate; };
static const SSlice KSlices[] = {		// Linux sdm845_data (probe_target_ways 0 for all)
	{ 1, 2816, 1, 0, 0, 0xffc, 0x2, ETrue },	// CPUSS
	{ 2, 512, 2, 1, 0, 0x0, 0xf0, EFalse },		// VIDSC0
	{ 3, 512, 2, 1, 0, 0x0, 0xf0, EFalse },		// VIDSC1
	{ 4, 563, 2, 1, 2, 0x0, 0xe, EFalse },		// ROTATOR
	{ 5, 2816, 1, 0, 0, 0xffc, 0x2, EFalse },	// VOICE
	{ 6, 2816, 1, 0, 0, 0xffc, 0x2, EFalse },	// AUDIO
	{ 7, 1024, 2, 0, 0, 0xfc, 0xf00, EFalse },	// MDMHPGRW
	{ 8, 2816, 1, 0, 0, 0xffc, 0x2, EFalse },	// MDM (the modem)
	{ 10, 2816, 1, 0, 0, 0xffc, 0x2, EFalse },	// CMPT
	{ 11, 512, 1, 1, 0, 0xc, 0x0, EFalse },		// GPUHTW
	{ 12, 2304, 1, 0, 0, 0xff0, 0x2, EFalse },	// GPU
	{ 13, 256, 2, 0, 0, 0x0, 0x1, ETrue },		// MMUHWT
	{ 15, 2816, 1, 0, 0, 0xffc, 0x2, EFalse },	// CMPTDMA
	{ 16, 2816, 1, 0, 0, 0xffc, 0x2, EFalse },	// DISP
	{ 17, 2816, 1, 0, 0, 0xffc, 0x2, EFalse },	// VIDFW
	{ 20, 1024, 2, 1, 0, 0x0, 0xf00, EFalse },	// MDMHPFX
	{ 21, 1024, 0, 1, 0, 0x1e, 0x0, EFalse },	// MDMPNG
	{ 22, 1024, 1, 1, 0, 0xffc, 0x2, EFalse },	// AUDHW
	};

static TBool Done;

static TUint8* MapRegion(TUint32 aPhys, TUint32 aSize)
	{
	DPlatChunkHw* c = NULL;
	NKern::ThreadEnterCS();
	TInt r = DPlatChunkHw::New(c, aPhys, aSize, EMapAttrSupRw | EMapAttrFullyBlocking);
	NKern::ThreadLeaveCS();
	return r == KErrNone ? (TUint8*)c->LinearAddress() : NULL;	// kept mapped: a one-off at boot
	}

TInt Llcc_Init()
	{
	if (Done)
		return KErrNone;
	TUint8* b = MapRegion(KBroadcast, KBroadcastSize);
	TUint8* l0 = MapRegion(KLlcc0 + (KCommonStatus0 & ~0xfffu), 0x1000);
	if (!b || !l0)
		return KErrNoMemory;
	TUint32 banks = *(volatile TUint32*)(l0 + (KCommonStatus0 & 0xfff)) >> 28;
	if (!banks)
		banks = 4;												// the four llcc banks in the 6T's DTB
	Kern::Printf("[llcc] before: MDM slice attr1 %08x attr0 %08x", *(volatile TUint32*)(b + 0x21004 + 8 * 8),
		*(volatile TUint32*)(b + 0x21000 + 8 * 8));
	for (TUint i = 0; i < sizeof(KSlices) / sizeof(KSlices[0]); ++i)
		{
		const SSlice& s = KSlices[i];
		TUint32 lines = (TUint32)s.iMaxCapKB * 1024 / banks >> 6;	// 64-byte cache lines per bank
		TUint32 attr1 = s.iMode | (TUint32)s.iFixed << 3 | (TUint32)s.iPriority << 4 | lines << 16;
		TUint32 attr0 = s.iRes | (TUint32)s.iBonus << 16;
		*(volatile TUint32*)(b + 0x21004 + 8 * s.iId) = attr1;
		*(volatile TUint32*)(b + 0x21000 + 8 * s.iId) = attr0;
		}
	TInt failed = 0;
	for (TUint i = 0; i < sizeof(KSlices) / sizeof(KSlices[0]); ++i)
		{
		const SSlice& s = KSlices[i];
		if (!s.iActivate)
			continue;
		volatile TUint32* ctrl = (volatile TUint32*)(b + 0x1000 * s.iId);
		volatile TUint32* status = (volatile TUint32*)(b + 0x1000 * s.iId + 4);
		*ctrl = KActivate << 1 | 1;								// opcode activate + trigger
		*ctrl = KActivate << 1;									// trigger cleared
		TInt n = 0;
		while ((*status & KDeactivate) && ++n < 100)
			Kern::NanoWait(1000);
		failed += n >= 100;
		}
	Done = ETrue;
	Kern::Printf("[llcc] %d banks, %d slices programmed, activation failures %d", banks,
		(TInt)(sizeof(KSlices) / sizeof(KSlices[0])), failed);
	return failed ? KErrTimedOut : KErrNone;
	}

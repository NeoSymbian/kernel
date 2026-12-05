// SPDX-License-Identifier: Apache-2.0
//
// qcom_bootctrl.cpp -- docs fajita.md OP13: the A/B slot state ABL keeps in the GPT, read only. The layout is the
// Pixel's (sdm670_assp/qcom_bootctrl.cpp, FS5b): byte 6 of the boot_a / boot_b entries' attribute field (attribute
// bits 48-55) = priority (bits 0-1), active (2), retry count (3-5), successful (6), unbootable (7). On the 6T they
// sit in UFS LUN 4's GPT, in 4 KB blocks, read through Ufs_ReadPart in 512-byte sectors.
// Unlike the Pixel's, OnePlus's ABL counts a slot's tries on normal boots itself (seen 2026-12-05: slot b 6 -> 5 after
// one boot), so there is no BootCount here: the one write is "this slot booted successfully" (A64Slot_MarkOk, which
// neoui calls through HAL ENeoHalBootOk once the launcher is drawn). It goes through Ufs_WriteGptSector, which lets
// only the slot bytes and the GPT CRCs change: both copies, the backup first, each read back with its CRCs.
#include <kernel/kern_priv.h>
#include "a64_blk.h"
#include "a64_device.h"
#include "ufshcd.h"

const TInt KMaxEntryBytes = 128 * 128;
const TUint8 KActive = 1 << 2, KOk = 1 << 6, KUnbootable = 1 << 7;

static TUint32 Crc32(const TUint8* aP, TInt aLen)			// IEEE 802.3, as the GPT uses
	{
	TUint32 c = ~0u;
	while (aLen--)
		{
		c ^= *aP++;
		for (TInt k = 0; k < 8; ++k)
			c = c & 1 ? (c >> 1) ^ 0xedb88320 : c >> 1;
		}
	return ~c;
	}
static TUint32 Get32(const TUint8* p) { return p[0] | p[1] << 8 | p[2] << 16 | (TUint32)p[3] << 24; }
static TUint64 Get64(const TUint8* p) { return Get32(p) | (TUint64)Get32(p + 4) << 32; }
static void Put32(TUint8* p, TUint32 v) { p[0] = (TUint8)v; p[1] = (TUint8)(v >> 8); p[2] = (TUint8)(v >> 16); p[3] = (TUint8)(v >> 24); }

static TInt Lun = -1, Per;								// boot_a's LUN and its 512-byte sectors per block

struct TGpt
	{
	TUint64 iHdrBlock, iEntBlock;						// in the LUN's own blocks, as the GPT counts
	TInt iEntries, iEntrySize, iSlot[2];				// iSlot: the entry index of boot_a, boot_b (-1: none)
	TUint8 iHdr[KA64BlkSector];
	TUint8 iEnt[KMaxEntryBytes];
	TUint8 Attr(TInt aSlot) const { return iEnt[iSlot[aSlot] * iEntrySize + 54]; }
	TInt Load(TUint64 aHdrBlock);
	};
static TGpt Primary, Backup;
static DMutex* Lock;
static TInt Current;										// 'a' / 'b', once read

static TBool NameIs(const TUint8* aE, const char* aName)	// the UTF-16 name at entry offset 56
	{
	for (TInt c = 0; ; ++c)
		{
		if (aE[56 + 2 * c] != (TUint8)aName[c] || aE[57 + 2 * c] != 0)
			return EFalse;
		if (!aName[c])
			return ETrue;
		}
	}

// the header in block aHdrBlock and its entry array, both CRCs checked, boot_a / boot_b found exactly once
TInt TGpt::Load(TUint64 aHdrBlock)
	{
	iHdrBlock = aHdrBlock;
	TInt r = Ufs_ReadPart(Lun, aHdrBlock * Per, 1, iHdr);	// the header fits in the block's first sector
	if (r != KErrNone)
		return r;
	const TUint32 hsize = Get32(iHdr + 12);
	if (memcompare(iHdr, 8, (const TUint8*)"EFI PART", 8) != 0 || hsize < 92 || hsize > KA64BlkSector)
		return KErrCorrupt;
	const TUint32 hcrc = Get32(iHdr + 16);
	Put32(iHdr + 16, 0);
	const TBool hok = Crc32(iHdr, hsize) == hcrc;
	Put32(iHdr + 16, hcrc);
	iEntBlock = Get64(iHdr + 72);
	iEntries = Get32(iHdr + 80);
	iEntrySize = Get32(iHdr + 84);
	const TInt bytes = iEntries * iEntrySize;
	if (!hok || iEntrySize < 128 || bytes <= 0 || bytes > KMaxEntryBytes || bytes % KA64BlkSector)
		return KErrCorrupt;
	r = Ufs_ReadPart(Lun, iEntBlock * Per, bytes / KA64BlkSector, iEnt);
	if (r != KErrNone)
		return r;
	if (Crc32(iEnt, bytes) != Get32(iHdr + 88))
		return KErrCorrupt;
	TInt found[2] = { 0, 0 };
	iSlot[0] = iSlot[1] = -1;
	for (TInt i = 0; i < iEntries; ++i)
		for (TInt s = 0; s < 2; ++s)
			if (NameIs(iEnt + i * iEntrySize, s ? "boot_b" : "boot_a") && ++found[s] == 1)
				iSlot[s] = i;
	return found[0] == 1 && found[1] == 1 ? KErrNone : KErrNotFound;
	}

// boot_a's LUN, then both GPT copies, which must agree on the slot bytes. Under Lock
static TInt LoadBoth()
	{
	if (Lun < 0)
		{
		TUint64 first, count;
		TInt lun, r = Ufs_FindPart("boot_a", lun, first, count);
		if (r != KErrNone)
			return r;
		Lun = lun;
		}
	Per = Ufs_BlockSize(Lun) / KA64BlkSector;
	if (Per <= 0)
		return KErrNotReady;
	TInt r = Primary.Load(1);
	if (r == KErrNone)
		r = Backup.Load(Get64(Primary.iHdr + 32));			// the primary's AlternateLBA
	if (r == KErrNone && (Primary.Attr(0) != Backup.Attr(0) || Primary.Attr(1) != Backup.Attr(1)))
		r = KErrCorrupt;
	return r;
	}

static void Fmt(TDes8& aOut, const char* aFmt, ...)
	{
	VA_LIST list;
	VA_START(list, aFmt);
	Kern::AppendFormat(aOut, aFmt, list);
	VA_END(list);
	}

// Kern::Printf formats into 256 bytes and faults past them: long results go out in pieces
static void PrintLong(const TDesC8& aText)
	{
	for (TInt i = 0; i < aText.Length(); i += 200)
		{
		TPtrC8 piece = aText.Mid(i, Min(200, aText.Length() - i));
		Kern::Printf("[slot] %S", &piece);
		}
	}

static void Describe(TDes8& aOut, TInt aSlot, TUint8 aAttr)
	{
	Fmt(aOut, "%c %02x: priority %d%s, retries %d%s%s", 'a' + aSlot, aAttr, aAttr & 3, aAttr & KActive ? " active" : "",
		(aAttr >> 3) & 7, aAttr & KOk ? ", successful" : "", aAttr & KUnbootable ? ", UNBOOTABLE" : "");
	}

static void Locked(TBool aEnter)
	{
	if (aEnter)
		{
		NKern::ThreadEnterCS();
		if (!Lock)
			{
			_LIT(KLockName, "BootCtrl");
			Kern::MutexCreate(Lock, KLockName, KMutexOrdGeneral0);
			}
		Kern::MutexWait(*Lock);
		}
	else
		{
		Kern::MutexSignal(*Lock);
		NKern::ThreadLeaveCS();
		}
	}

// the active slot as ABL left it; 'a' (not remembered) while UFS or the GPT can't be read yet
TInt A64Slot_Current()
	{
	if (Current)
		return Current;
	Locked(ETrue);
	TInt r = LoadBoth();
	TBuf8<160> d;
	if (r == KErrNone)
		{
		const TBool a = Primary.Attr(0) & KActive, b = Primary.Attr(1) & KActive;
		Current = b && !a ? 'b' : 'a';
		Describe(d, 0, Primary.Attr(0));
		d.Append((const TUint8*)"; ", 2);
		Describe(d, 1, Primary.Attr(1));
		}
	Locked(EFalse);
	Kern::Printf("[slot] booted from slot %c (GPT on lun %d -> %d) %S", Current ? Current : 'a', Lun, r, &d);
	return Current ? Current : 'a';
	}

void A64Slot_Show(TDes8& aOut)
	{
	const TInt cur = A64Slot_Current();
	Locked(ETrue);
	TInt r = LoadBoth();
	if (r == KErrNone)
		{
		Fmt(aOut, "current %c; ", cur);
		Describe(aOut, 0, Primary.Attr(0));
		aOut.Append((const TUint8*)"; ", 2);
		Describe(aOut, 1, Primary.Attr(1));
		Fmt(aOut, "; lun %d GPT copies at blocks %d and %d agree", Lun, (TInt)Primary.iHdrBlock,
			(TInt)Backup.iHdrBlock);
		}
	else
		Fmt(aOut, "GPT on lun %d -> %d", Lun, r);
	Locked(EFalse);
	}

// set the slot byte in one copy: the entry sector, then the header sector, then read back
static TInt Update(TGpt& aG, TInt aSlot, TUint8 aNew, TBool aDryRun, TDes8& aOut)
	{
	const TInt off = aG.iSlot[aSlot] * aG.iEntrySize + 54, bytes = aG.iEntries * aG.iEntrySize;
	const TUint32 oldEnt = Get32(aG.iHdr + 88), oldHdr = Get32(aG.iHdr + 16);
	const TUint8 old = aG.iEnt[off];
	aG.iEnt[off] = aNew;
	Put32(aG.iHdr + 88, Crc32(aG.iEnt, bytes));
	Put32(aG.iHdr + 16, 0);
	Put32(aG.iHdr + 16, Crc32(aG.iHdr, Get32(aG.iHdr + 12)));
	const TUint64 entSector = aG.iEntBlock * Per + off / KA64BlkSector;
	Fmt(aOut, "[hdr %d: sector %d+%d %02x>%02x crc %08x>%08x hcrc %08x>%08x] ", (TInt)aG.iHdrBlock, (TInt)entSector,
		off % KA64BlkSector, old, aNew, oldEnt, Get32(aG.iHdr + 88), oldHdr, Get32(aG.iHdr + 16));
	if (aDryRun)
		return KErrNone;
	TInt r = Ufs_WriteGptSector(entSector, aG.iEnt + (off / KA64BlkSector) * KA64BlkSector);
	if (r == KErrNone)
		r = Ufs_WriteGptSector(aG.iHdrBlock * Per, aG.iHdr);
	if (r == KErrNone)
		r = aG.Load(aG.iHdrBlock);						// read back: both CRCs and the byte
	if (r == KErrNone && aG.iEnt[off] != aNew)
		r = KErrCorrupt;
	return r;
	}

// "slot ok" (aDryRun: what would be written) / "slot ok now" and HAL ENeoHalBootOk: the booted slot successful
TInt A64Slot_MarkOk(TBool aDryRun, TDes8& aOut)
	{
	const TInt slot = A64Slot_Current() - 'a';
	Locked(ETrue);
	TInt r = Current ? LoadBoth() : KErrNotReady;
	if (r == KErrNone)
		{
		const TUint8 old = Primary.Attr(slot);
		if (old & KOk)
			Fmt(aOut, "slot %c already successful (%02x)", 'a' + slot, old);
		else
			{
			Fmt(aOut, "%s slot %c successful: ", aDryRun ? "would mark" : "marking", 'a' + slot);
			r = Update(Backup, slot, old | KOk, aDryRun, aOut);			// the backup first
			if (r == KErrNone)
				r = Update(Primary, slot, old | KOk, aDryRun, aOut);
			if (!aDryRun && r == KErrNone)
				r = LoadBoth();										// both copies again, agreeing
			Fmt(aOut, "-> %d", r);
			}
		}
	else
		Fmt(aOut, "GPT -> %d: nothing written", r);
	Locked(EFalse);
	PrintLong(aOut);
	return r;
	}

static TA64DevState SlotStatus(TDes8& aDetail)
	{
	TBuf8<400> b;
	A64Slot_Show(b);
	aDetail.Append(b.Left(aDetail.MaxLength() - aDetail.Length()));
	return Current ? EA64DevOk : EA64DevError;
	}
A64_DEVICE("slot", "A/B boot slots", "qcom_bootctrl", SlotStatus);

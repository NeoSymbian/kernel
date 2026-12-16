// SPDX-License-Identifier: Apache-2.0
// qcom_venus.h -- Venus, the video codec (qcom_venus.cpp, docs hardware/venus.md VN1-VN4). Thread context.
#ifndef QCOM_VENUS_H
#define QCOM_VENUS_H
// HAL 0x4e2c (a64_variant.cpp): a1 = SIo { op | segment << 8; offset; len; buf } in user memory. CommDD.
//   0 = the .mdt in buf: power on (bandwidth, GCC, GDSC, clocks), then TrustZone init_image + mem_setup (PAS 9)
//   1 = len bytes of program header `segment`'s file data at `offset` (<= 64 KB)
//   2 = done: auth_and_reset, then the content-protection ranges (mem_protect_video_var)
//   3 = state, written back into the SIo: { step (0 off, 1 loading, 2 running), error, WRAPPER_HW_VERSION,
//       CPU_CS_SCIACMDARG0 }
//   4 = stop: PAS shutdown, clocks off, GDSCs collapsed
//   5 = vcodec0 power, offset 1 on / 0 off (its GDSC handed to the firmware: HW control)
// VN3-VN4, the HFI driver's ops (docs hardware/venus.md):
//   6 = alloc: len bytes (rounded up to 4 KB, <= 256 MB), segment bit 0 = cached (else uncached, for the HFI queues);
//       written back { handle (a shared chunk in the caller's process), IOVA in 0x80000000-0xdfffffff, size, 0 }.
//       The first alloc attaches Venus's streams 0x10a0/0x10a8/0x10b0 to an SMMU context; buffers are first-fit, so
//       the first one gets 0x80000000
//   7 = free the buffer at IOVA offset (unmapped from the SMMU; the pages go when the caller's handle closes too)
//   8 = sync len bytes at IOVA offset of a cached buffer, segment = direction: 0 the CPU wrote and Venus will read,
//       1 Venus will write, 2 Venus wrote and the CPU will read
//   9 = wait: a2 = TRequestStatus*, completed with the wrapper's interrupt status bits (A2H 0x4, watchdog 0x10)
//       once Venus interrupts (at once if it did since the last completion); one at a time (KErrInUse); op 4 ends it
//       with KErrAbort
//   10 = complete the caller's op 9 request with KErrCancel
//   11 = read the Venus register at offset (< 0xff000): written back into the SIo's len; 12 = write len to it.
//       Both KErrNotReady while Venus is off
//   13 = performance level, offset 0 = venus_clk_src on XO (19.2 MHz) + the keepalive vote (2500 kBps on MM3/MM2),
//       1 = 100 MHz from video PLL0 (400 MHz / 4) + the 1080p30 decode vote (66250 kBps average, 82375 peak).
//       KErrNotReady while Venus is off; if the PLL won't lock (or the switch fails) it's back at 0 with the error
//   op 4 (stop) also frees every buffer and drops to level 0
TInt Venus_Hal(TAny* a1, TAny* a2);
void Venus_Monitor(TInt aArgc, const TPtrC8* aArg, const TUint64* aNum);	// the debug monitor's "venus"
#endif

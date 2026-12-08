// SPDX-License-Identifier: Apache-2.0
// qcom_venus.h -- Venus, the video codec (qcom_venus.cpp, docs hardware/venus.md VN1-VN2). Thread context.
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
TInt Venus_Hal(TAny* a1, TAny* a2);
#endif

<!-- SPDX-License-Identifier: Apache-2.0 -->
# sdm845_assp: Qualcomm SDM845

The SoC drivers for SDM845 boards: today the OnePlus 6T (`fajita_variant`). The port plan, the facts read from the
phone and the stages OP0–OP13 are in docs `fajita.md`.

Most SDM845 blocks sit at the same addresses as SDM670's (GIC, SPMI, USB, RPMh, SMEM, QMP, MSS, IPA, WCN3990). A
driver is copied here from `sdm670_assp` when the stage that needs it comes, with SDM845's tables (owner, 2026-11-26).
A fix to a shared block goes into both copies until the two folders are merged.

Empty in OP2: the board boots on the framebuffer console with no SoC drivers.

OP10 (the modem, 2026-12-03) copied the telephony drivers: `qcom_smem`, `qcom_smp2p`, `qcom_qmp`, `qcom_fat16`,
`qcom_glink`, `qcom_llcc`, `qcom_pas`, `qcom_adsp`, `qcom_ipa`, `qcom_mss`, `qcom_telhal`, `qcom_telmon` (+ `qcom_ipc.h`,
`qcom_wcn3990.h`). What differs from `sdm670_assp`: the 6T's carve-outs (mpss, mba, adsp, ipa-fw, WLAN MSA), the ADSP
doorbell bits 8/10, SDM845's LLCC slice table, no SMEM 134 board record, no Wi-Fi supplies or driver (OP11), and the
partitions read by GPT name on any UFS LUN (`ufshcd.cpp` `Ufs_FindPart`/`Ufs_ReadPart`, read only).

OP11 (Wi-Fi) copied `qcom_wcn3990.cpp` unchanged (the same block, IRQs and SMMU stream); the 6T's PM8998 Wi-Fi rails are
voted in `qcom_mss.cpp`, and telhal's WlanMsa op 2 tells WIFID the MSA carve-out's address.

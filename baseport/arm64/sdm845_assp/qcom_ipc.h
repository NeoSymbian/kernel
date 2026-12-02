// SPDX-License-Identifier: Apache-2.0
// qcom_ipc.h -- the APCS IPC doorbell (APCS GLB 0x17990000, register +0xc): writing bit n interrupts a remote
// processor. Bits (the 6T's DTB): AOP QMP 0, modem GLINK 12, modem SMP2P 14, ADSP GLINK 8, ADSP SMP2P 10 (24/26 are
// the SLPI's on SDM845; on SDM670 they are the ADSP's). Written from Linux drivers/mailbox/qcom-apcs-ipc-mailbox.c.
#ifndef QCOM_IPC_H
#define QCOM_IPC_H
#include "board.h"

const TInt KIpcAop = 0, KIpcModemGlink = 12, KIpcModemSmp2p = 14, KIpcAdspGlink = 8, KIpcAdspSmp2p = 10;

inline void Ipc_Kick(TInt aBit)
	{
	__e32_memory_barrier();									// the data the remote reads lands first
	*(volatile TUint32*)(A64_Io(0x17990000) + 0xc) = 1u << aBit;
	}
#endif

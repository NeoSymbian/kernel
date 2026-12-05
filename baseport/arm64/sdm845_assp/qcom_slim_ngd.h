// SPDX-License-Identifier: Apache-2.0
// qcom_slim_ngd.h -- the SDM845 audio SLIMbus satellite (qcom_slim_ngd.cpp, docs fajita.md OP12c)
#ifndef QCOM_SLIM_NGD_H
#define QCOM_SLIM_NGD_H
TInt Slim_Start();										// HAL SlimStart: the ADSP powered the bus (our side waits)
TInt Slim_Ensure();										// our side up now (thread context), at the first audio use
TInt Slim_StartNow();
void Slim_Forget();										// a new ADSP generation: start again at the next use									// the monitor's: asynchronous, on its own thread
TBool Slim_Ready();										// the codec's devices have logical addresses
void Slim_Report(void (*aSay)(const char*, ...));		// the monitor's "audio slim"
// value elements of the codec's PGD (aDev 0) or IFD (1): up to 16 bytes, thread context, polled
TInt Slim_ValueRead(TInt aDev, TUint aOffset, TUint8* aOut, TInt aLen);
TInt Slim_ValueWrite(TInt aDev, TUint aOffset, const TUint8* aData, TInt aLen);
TInt Wcd_Read(TUint16 aReg, TUint8& aValue);			// the WCD9340's 16-bit registers (paged through 0x800)
TInt Wcd_Write(TUint16 aReg, TUint8 aValue);
TInt Wcd_IfWrite(TUint16 aReg, TUint8 aValue);			// the interface device (port registers, page 0)
TInt Slim_Channel(TBool aOn, TUint8 aPort, TUint8 aCh, TBool aSink);	// a 48 kHz 16-bit data channel (OP12d)
#endif

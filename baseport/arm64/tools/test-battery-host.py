#!/usr/bin/env python3
# SPDX-License-Identifier: Apache-2.0
"""Actual-source read-only battery regression harness (no target hardware): the Pixel's PM660 driver and the 6T's
bq27xxx + PMI8998 driver."""
import os
from pathlib import Path
import subprocess
import tempfile
FILES = {
    'include/kernel/kern_priv.h': r'''

#pragma once
#include <cstdint>
#include <vector>
#include <string>
typedef int TInt;typedef unsigned TUint32;typedef unsigned long long TUint64;typedef unsigned char TUint8;typedef bool TBool;typedef void TAny;
const int KErrNone=0,KErrNotSupported=-5,KErrNotReady=-18,KChunkShiftBy0=0;
const bool ETrue=true,EFalse=false;
struct TDes8 { std::string text; std::vector<unsigned char> data; };
template<int N> struct TBuf8:TDes8 { void Append(TUint8 x){data.push_back(x);} };
namespace Kern { inline int& CurrentThread(){static int x;return x;} inline int ThreadDesWrite(int*,void* target,const TDes8& v,int,int,void*){if(!target)return -38;*(TDes8*)target=v;return 0;} }
''',
    'include/a64_device.h': r'''

#pragma once
enum TA64DevState { EA64DevAbsent,EA64DevOff,EA64DevStarting,EA64DevOk,EA64DevPartial,EA64DevError };
void A64Device_Format(TDes8&,const char*,...);
#define A64_DEVICE(a,b,c,d)
''',
    'include/a64_dbgmon.h': r'''
void A64Mon_Say(const char*,...);
''',
    'test.cpp': r'''

#include <kernel/kern_priv.h>
#include <map>
#include <cassert>
#include <cstdarg>
#include <cstdio>
static std::map<unsigned,int> bytes;
static int reads, bus=0x50000000;
static std::map<unsigned,std::vector<int> > scripted;
static std::map<unsigned,unsigned> calls;
int Spmi_Read(unsigned sid,unsigned addr){assert(sid==0);++reads;unsigned index=calls[addr]++;if(scripted.count(addr) && index<scripted[addr].size())return scripted[addr][index];return bytes.count(addr)?bytes[addr]:-1;}
int Spmi_Version(){return bus;}
void A64Device_Format(TDes8& d,const char* f,...){char b[256];va_list a;va_start(a,f);vsnprintf(b,sizeof(b),f,a);va_end(a);d.text+=b;}
void A64Mon_Say(const char*,...){}
#include "qcom_battery.cpp"
void init(){bytes.clear();scripted.clear();calls.clear();reads=0;bus=0x50000000;unsigned addresses[]={0x104,0x105,0x1210,0x4005,0x4105,0x4110,0x4046,0x4048,0x4109,0x4010,0x4009,0x400a,0x41a0,0x41a1,0x41a6,0x41a7,0x1310,0x160b,0x1006,0x1007};int values[]={0x51,0x1b,0,0x10,0x11,0,0x80,0,0,2,128,128,0xcc,0x8c,0xcc,0x8c,0x10,0x11,2,0};for(int i=0;i<20;++i)bytes[addresses[i]]=values[i];}
int main(){unsigned a[8];init();auto original=bytes;assert(A64BatteryRead(a)==0 && a[1]==63 && a[3]==50 && a[4]==4399891 && a[7]==2);assert(bytes==original);for(int raw:{0,1,254,255}){init();bytes[0x4009]=bytes[0x400a]=raw;A64BatteryRead(a);assert(a[3]==(raw==0?0:raw==1?1:raw==254?99:100));}
init();bytes[0x400a]=5;A64BatteryRead(a);assert(!(a[1]&2) && reads<100);
init();bytes[0x41a6]=5;A64BatteryRead(a);assert(!(a[1]&4) && reads<100);
for(unsigned reg:{0x4010,0x4046}){init();bytes[reg]=0;A64BatteryRead(a);assert(!(a[1]&2));}
for(unsigned reg:{0x4048,0x4109}){init();bytes[reg]=reg==0x4048?1:0x80;A64BatteryRead(a);assert(!(a[1]&6));}
init();bytes[0x1210]=0x20;A64BatteryRead(a);assert(a[2]==0 && !(a[1]&6) && a[7]==3);
for(int phase=0;phase<8;++phase){init();bytes[0x1006]=phase;A64BatteryRead(a);assert(a[7]==(phase<=4?2:phase<=6?4:3));}
init();bytes[0x160b]=0;A64BatteryRead(a);assert(a[7]==1 && a[5]==1 && a[6]==0);
init();bytes[0x1007]=0x20;A64BatteryRead(a);assert(a[7]==3);
init();bytes[0x105]=0;assert(A64BatteryRead(a)==KErrNotSupported && a[1]==0);
init();bytes[0x4005]=-1;A64BatteryRead(a);assert(!(a[1]&7) && (a[1]&24));
init();bus=-18;assert(A64BatteryRead(a)==KErrNotReady && reads==0);
init();TDes8 out;assert(A64Battery_Hal(&out)==0 && out.data.size()==32 && out.data[0]==1 && out.data[4]==63 && out.data[12]==50);assert(A64Battery_Hal(0)==-38);
TDes8 detail;assert(BatteryStatus(detail)==EA64DevPartial);init();bytes[0x4010]=0;TDes8 unknown;BatteryStatus(unknown);assert(unknown.text.find("percent unknown")!=std::string::npos);
init();scripted[0x4009]={128,129,130,131,132};scripted[0x400a]={5,6,7,8,9};A64BatteryRead(a);assert(!(a[1]&2) && calls[0x4009]==5 && calls[0x400a]==5);
init();scripted[0x41a0]={0,1,2,3,4};scripted[0x41a6]={5,6,7,8,9};A64BatteryRead(a);assert(!(a[1]&4) && calls[0x41a0]==5 && calls[0x41a6]==5);
init();scripted[0x1310]={16,0,16,0,16,0,16,0,16,0};A64BatteryRead(a);assert(!(a[1]&56) && calls[0x1310]==10);
init();scripted[0x4009]={-34};A64BatteryRead(a);assert(!(a[1]&2) && (a[1]&4) && calls[0x4009]==1);
init();bytes[0x1006]=-34;A64BatteryRead(a);assert((a[1]&8) && !(a[1]&48));
init();bytes[0x104]=-34;assert(A64BatteryRead(a)==-34 && !a[1]);
puts("PASS: battery actual-source identity, readiness, shadows/retry bounds, endpoints, 64-bit voltage, USB/state, partial validity and wire checks");}
''',
}

FAJITA = {
    'include/kernel/kern_priv.h': FILES['include/kernel/kern_priv.h'].replace('typedef bool TBool;', 'typedef bool TBool;typedef short TInt16;typedef unsigned short TUint16;typedef unsigned TUint;').replace('KErrNotReady=-18,', 'KErrNotReady=-18,KErrAccessDenied=-21,KErrNotFound=-1,').replace('namespace Kern {', 'namespace Kern { inline void NanoWait(unsigned){} inline void Printf(const char*,...){}'),
    'include/a64_device.h': FILES['include/a64_device.h'],
    'include/a64_dbgmon.h': FILES['include/a64_dbgmon.h'],
    'test.cpp': r'''
#include <kernel/kern_priv.h>
#include <map>
#include <cassert>
#include <cstdarg>
#include <cstdio>
static std::map<unsigned,int> pmi;                 // SID 2 registers
static std::map<unsigned,int> words;               // gauge commands
static int devtype, opened, writes, badaddr, spmiw;
int Spmi_Version(){return 0x50000000;}
int Spmi_Read(unsigned sid,unsigned addr){assert(sid==2);return pmi.count(addr)?pmi[addr]:-1;}
int Spmi_Write(unsigned sid,unsigned addr,unsigned v){assert(sid==2&&(addr==0x1061||addr==0x1370)&&v<=60);pmi[addr]=v;++spmiw;return 0;}  // the only two writes
int I2c_Open(TInt e,unsigned long se,TInt khz){assert(e==1&&se==0xa88000&&khz==100);++opened;return 3;}
int I2c_Xfer(TInt e,unsigned addr,const unsigned char* w,int wn,unsigned char* r,int rn){
  assert(e==1); if(addr!=0x55){++badaddr;return -1;}
  if(wn==3){assert(w[0]==0&&w[1]==1&&w[2]==0&&rn==0);++writes;return 0;}     // DEVICE_TYPE: the only write
  assert(wn==1&&rn==2);int v=w[0]==0?devtype:(words.count(w[0])?words[w[0]]:-1);if(v<0)return -1;r[0]=v&0xff;r[1]=v>>8;return 0;}
void A64Device_Format(TDes8& d,const char* f,...){char b[256];va_list a;va_start(a,f);vsnprintf(b,sizeof(b),f,a);va_end(a);d.text+=b;}
void A64Mon_Say(const char*,...){}
#include "fajita_battery.cpp"
static void reset(int type){Map=0;DeviceType=-1;Opened=-18;devtype=type;opened=writes=badaddr=spmiw=0;pmi.clear();words.clear();
  unsigned ra[]={0x104,0x105,0x1310,0x160b,0x1006,0x1007};int rv[]={0x51,0x15,0x10,0x11,2,0};for(int i=0;i<6;++i)pmi[ra[i]]=rv[i];}
int main(){unsigned a[8];
reset(0x0541);words[0x08]=4012;words[0x2c]=73;assert(A64BatteryRead(a)==0&&a[0]==1&&a[1]==63&&a[2]==1&&a[3]==73&&a[4]==4012000&&a[5]==1&&a[6]==1&&a[7]==2);
assert(writes==1&&opened==1&&badaddr==0);A64BatteryRead(a);assert(writes==1&&opened==1);          // identified once
reset(0x0421);words[0x04]=3900;words[0x1c]=55;assert(A64BatteryRead(a)==0&&a[3]==55&&a[4]==3900000);  // the bq27411 map
reset(0x0541);words[0x08]=3900;words[0x2c]=101;A64BatteryRead(a);assert(!(a[1]&2)&&(a[1]&4));        // SOC out of range
reset(0x0541);words[0x08]=1200;words[0x2c]=50;A64BatteryRead(a);assert(a[2]==0&&!(a[1]&6)&&a[7]==3);   // no sane cell
reset(0x1234);A64BatteryRead(a);assert(Map==0&&!(a[1]&7)&&(a[1]&24));                                // unknown gauge: charger only
reset(0x0541);words[0x08]=4000;words[0x2c]=50;pmi[0x105]=0x1b;A64BatteryRead(a);assert(a[1]==7);       // not a PMI8998: no charger
for(int phase=0;phase<8;++phase){reset(0x0541);words[0x08]=4000;words[0x2c]=50;pmi[0x1006]=phase;A64BatteryRead(a);assert(a[7]==(phase<=4?2:phase<=6?4:3));}
reset(0x0541);words[0x08]=4000;words[0x2c]=50;pmi[0x160b]=0;A64BatteryRead(a);assert(a[7]==1&&a[6]==0);
reset(0x0541);assert(Word(0x00)==KErrAccessDenied||Map==0);A64BatteryRead(a);assert(Word(0x00)==KErrAccessDenied&&Word(0x3c)==KErrAccessDenied);
reset(0x0541);words[0x08]=4000;words[0x2c]=50;TDes8 out;assert(A64Battery_Hal(&out)==0&&out.data.size()==32&&out.data[12]==50);
TDes8 d;assert(BatteryStatus(d)==EA64DevPartial&&d.text.find("bq27541")!=std::string::npos);
// the charger: the policy, the input limit, then ChargerTick's writes
assert(!ChargeAllowed(false,250,true)&&!ChargeAllowed(false,250,false));
assert(ChargeAllowed(true,20,false)&&!ChargeAllowed(true,19,false)&&ChargeAllowed(true,430,false)&&!ChargeAllowed(true,431,false));
assert(ChargeAllowed(true,5,true)&&!ChargeAllowed(true,0,true)&&ChargeAllowed(true,449,true)&&!ChargeAllowed(true,450,true));
assert(IclFor(0x01)==20&&IclFor(0x04)==60&&IclFor(0x08)==60&&IclFor(0x10)==20&&IclFor(-1)==20&&KFccOn==0x28);
reset(0x0541);words[0x06]=2731+275;words[0x08]=4100;words[0x2c]=92;pmi[0x1061]=0;pmi[0x1307]=1;pmi[0x1308]=4;pmi[0x1370]=0x14;
ChargerTick();assert(pmi[0x1061]==0x28&&pmi[0x1370]==60&&spmiw==2);     // ABL's 0 mA -> 1 A; CDP -> 1.5 A
ChargerTick();assert(spmiw==2);                                            // nothing changed: nothing written
words[0x06]=2731+450;ChargerTick();assert(pmi[0x1061]==0);                // 45 C: off
words[0x06]=2731+440;ChargerTick();assert(pmi[0x1061]==0);                // 44 C: stays off (hysteresis)
words[0x06]=2731+430;ChargerTick();assert(pmi[0x1061]==0x28);             // 43 C: on again
words[0x06]=2731;ChargerTick();assert(pmi[0x1061]==0);                    // 0 C: off
words[0x06]=2731+275;words.erase(0x08);ChargerTick();assert(pmi[0x1061]==0);   // no voltage reading: off
reset(0x1234);pmi[0x1061]=0x28;pmi[0x1307]=1;pmi[0x1308]=1;pmi[0x1370]=60;ChargerTick();assert(pmi[0x1061]==0&&pmi[0x1370]==20);   // unknown gauge: off; SDP: 500 mA
reset(0x0541);words[0x06]=3006;words[0x08]=4100;pmi[0x105]=0x1b;pmi[0x1061]=0;ChargerTick();assert(spmiw==0);   // not a PMI8998: nothing written
reset(0x0541);words[0x06]=3006;words[0x08]=4100;pmi[0x1061]=0x28;pmi[0x1310]=0;pmi[0x1307]=1;pmi[0x1308]=4;pmi[0x1370]=0x14;ChargerTick();assert(spmiw==0);   // no USB: the limit is left
reset(0x0541);words[0x06]=3006;words[0x08]=4100;pmi[0x1061]=0x28;pmi[0x1307]=0;pmi[0x1308]=4;pmi[0x1370]=0x14;ChargerTick();assert(spmiw==0);   // APSD not done: the limit is left
assert(badaddr==0);
puts("PASS: fajita battery: both gauge maps, DEVICE_TYPE once, the command allow-list, ranges, PMI8998 identity, charge states, wire format, the charger policy and its two writes");}
''',
}

def main():
    source=Path(__file__).resolve().parents[1]/"sdm670_assp"
    with tempfile.TemporaryDirectory(prefix="neo-battery-") as directory:
        root=Path(directory)
        for name,content in FILES.items():
            p=root/name;p.parent.mkdir(parents=True,exist_ok=True);p.write_text(content)
        binary=root/"test"
        subprocess.run([os.environ.get("CXX","c++"),"-std=c++11","-Wall","-Wextra","-I",str(root/"include"),"-I",str(source),str(root/"test.cpp"),"-o",str(binary)],check=True)
        subprocess.run([str(binary)],check=True)
    source=Path(__file__).resolve().parents[1]
    with tempfile.TemporaryDirectory(prefix="neo-battery-fajita-") as directory:
        root=Path(directory)
        for name,content in FAJITA.items():
            p=root/name;p.parent.mkdir(parents=True,exist_ok=True);p.write_text(content)
        binary=root/"test"
        subprocess.run([os.environ.get("CXX","c++"),"-std=c++11","-Wall","-Wextra","-I",str(root/"include"),"-I",str(source/"sdm845_assp"),"-I",str(source/"fajita_variant/specific"),str(root/"test.cpp"),"-o",str(binary)],check=True)
        subprocess.run([str(binary)],check=True)
if __name__=="__main__": main()

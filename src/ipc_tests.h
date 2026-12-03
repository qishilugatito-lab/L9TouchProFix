#pragma once
// 1.0C.2 IPC session tests: producer rows written exactly as the driver writes them (stamped with the session it saw),
// consumer = ipc::pull used by the control program. Portable (Linux check and Windows test.exe).
#include "common.h"
#include <memory>
namespace ipctest{
inline int run(void(*req)(bool,const char*)){
 int n=0;auto R=[&](bool x,const char* m){req(x,m);n++;};
 auto S=std::make_unique<Shared>();Shared& s=*S;
 auto produce=[&](uint32_t session,int64_t t,int count,uint64_t& seq){for(int k=0;k<count;k++){auto& x=s.ring[s.ringWrite%kRing];x=LogSample{};x.seq=++seq;x.session=session;x.tUs=t+k*3400;x.hand=uint8_t(k&1);s.ringWrite++;}};
 uint64_t seq=0;int64_t t=5000000000LL;
 // session 1 (first control window)
 ipc::Cursor c1=ipc::begin(s,t);R(c1.session==1&&s.session==1,"first control session = generation 1");
 produce(1,t+1000,5000,seq);std::vector<LogSample> out;std::vector<LogEvent> ev;ipc::pull(s,c1,out,ev);
 R(out.size()==kRing&&c1.lost==5000-kRing,"session 1: overrun counted, ring content read");
 // control closes; rapid reopen: the ring still holds 4096 rows of session 1
 int64_t t2=t+30000000;ipc::Cursor c2=ipc::begin(s,t2);out.clear();ipc::pull(s,c2,out,ev);
 R(c2.session==2&&out.empty()&&c2.foreign==0,"relaunch: cursor at the current write position, 4096 historical rows never exported");
 // race: rows the driver recorded before it saw the new session (stamped 1, or older than the start) arrive after the cursor
 produce(1,t2-500,3,seq);produce(2,t2+100,7,seq);ipc::pull(s,c2,out,ev);
 R(out.size()==7&&c2.foreign==3,"rows of the previous session after the cursor are counted, not exported");
 bool ok=true;for(auto& x:out)if(x.session!=2||x.tUs<t2)ok=false;R(ok,"exported rows all belong to this session");
 // events follow the same rule
 auto& e=s.events[s.eventWrite%kEvRing];e=LogEvent{};e.session=1;e.tUs=t2+50;s.eventWrite++;auto& e2=s.events[s.eventWrite%kEvRing];e2=LogEvent{};e2.session=2;e2.tUs=t2+60;s.eventWrite++;
 ev.clear();ipc::pull(s,c2,out,ev);R(ev.size()==1&&ev[0].session==2,"events of another session are not exported");
 // driver restarted (orphan takeover keeps the positions) or IPC re-created from zero: resync, no bogus overrun
 uint64_t lostBefore=c2.lost;s.ringWrite=0;s.eventWrite=0;out.clear();produce(2,t2+200000,4,seq);ipc::pull(s,c2,out,ev);
 R(c2.resync>=1&&c2.lost==lostBefore&&out.size()==4,"ring reset: resynchronised without counting a false overrun");
 // a time discontinuity backwards (sample older than the session start) is not exported
 produce(2,t2-1000000,1,seq);size_t before=out.size();ipc::pull(s,c2,out,ev);R(out.size()==before,"rows older than the session start are not exported");
 // orphaned mapping takeover rules
 Shared o{};o.ownerAlive=1;o.ownerPid=100;
 R(!ipc::orphaned(o,100,true),"live owner in the same process (duplicate instance) is never taken over");
 R(!ipc::orphaned(o,200,true),"live owner in another live process is not taken over");
 R(ipc::orphaned(o,200,false),"owner process gone (vrserver crash) -> takeover");
 o.ownerAlive=0;R(ipc::orphaned(o,100,true),"clean Cleanup() -> takeover");
 o.version=6;R(!ipc::orphaned(o,200,false),"foreign layout/version is never touched");
 return n;
}
}

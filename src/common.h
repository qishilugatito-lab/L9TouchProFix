#pragma once
// L9 Touch Pro Fix 1.0C.5 (Claude candidate, experimental) - shared IPC layout + estimator + logger types.
#include <chrono>
#include <vector>
#include "filter10c5.h"
#include "eventlog.h"
// One monotonic clock for driver, control, ADB correlation and logs: steady_clock in integer microseconds
// (Windows: QueryPerformanceCounter, system wide, so values are comparable between processes).
inline int64_t steadyUs(){return std::chrono::duration_cast<std::chrono::microseconds>(std::chrono::steady_clock::now().time_since_epoch()).count();}
struct HandStatus{
 uint32_t index=0xffffffffu,valid=0,epoch=0,reason=0;
 uint64_t count=0,accepted=0,blocked=0,gaps=0,recoveries=0;
 V raw{},applied{},worldRaw{},worldApplied{},jump{},residual{};
 double peak=0,windowMs=0,speed=0,fitSpread=0,fitSpan=0;uint32_t fitAnchors=0;
 uint32_t guard=0,active=0;
 uint64_t released=0,absorbed=0,stacked=0,creeps=0,continued=0,gapKept=0,gapReleased=0,returns=0,implausible=0;
 double timeOffsetMs=0;
 // 1.0C.1
 uint64_t duplicates=0,bursts=0,outOfOrder=0,velHolds=0,samples=0,events=0;double lagMs=0;
 uint32_t shadow=0;uint64_t shadowAccepted=0,shadowReleased=0;   // passive diagnostics: what AUTO would have done
 uint64_t timeEvents=0,lowSpeed=0;   // 1.0C.2: time-hygiene callbacks (aggregated, not pushed as events); static-context decisions
 double lagSegMs=0;uint64_t freezeGuards=0;   // 1.0C.3 telemetry: segment latency estimate (not used by the model), frozen-pose guards
 // 1.0C.4 native-offset telemetry: state (0 CLEAN, 1 ACTIVE, 2 UNCOMPENSATED/AMBIGUOUS, 3 LOST), hypotheses, abstentions, largest
 // plausible native offset and uncertainty, native epochs (baseline re-anchoring)
 uint32_t nState=0,nHyp=1;uint64_t abstains=0,nSplits=0;double nOffset=0,nSigma=0;uint32_t nEpoch=0,reserved3=0;
 // 1.0C.5 (review 021): the passive shadow estimator publishes ALL of the above in D (1.0C.4 left the native-offset fields at
 // zero in D: driver.cpp copied them only from the active estimator). Angular cue telemetry; proposed (estimate) correction.
 uint64_t angSamples=0,angStrong=0,rotOnly=0,rotReturns=0,angIncons=0,angInvalid=0,jointDetects=0,mimicVetoes=0,jointCand=0,mimicCand=0;double angZp99=0,angLastZ=0;
 V proposed{};uint32_t abstaining=0,reserved4=0;
};
constexpr unsigned kRing=4096;    // ~22 s of both hands at 90 Hz
constexpr unsigned kEvRing=1024;
constexpr uint32_t kMagic=0x4c39103c,kVersion=10;
struct Shared{
 uint32_t magic=kMagic,version=kVersion;uint64_t heartbeat=0,driverTick=0;
 uint32_t enabled=0,automatic=0,reset=0,hookCount=0;
 uint32_t logging=0;          // passive diagnostics: full-rate samples + shadow estimator, never applies corrections
 uint32_t otherDriver=0;      // 1: an older L9 driver is loaded -> this one passes poses through (fail closed)
 uint64_t event[2]{},adbCount[2]{},clearCount[2]{};double mag[2]{};
 V manual[2]{};HandStatus status[2]{};
 int64_t driverStartUs=0;
 uint64_t ringWrite=0,eventWrite=0,droppedSamples=0,droppedEvents=0;
 // 1.0C.2 session generation: each control start increments session and reads only rows stamped with it (no stale ring
 // rows from an earlier control session); owner: driver process owning the IPC (orphaned mapping takeover after a
 // SteamVR restart while the control window stays open).
 uint32_t session=0,ownerPid=0,ownerAlive=0,reserved=0;int64_t sessionStartUs=0;
 uint32_t extended=0,reserved2=0;   // 1.0C.3: optional extended telemetry (orientation/angular velocity/acceleration), user consent (R)
 LogSample ring[kRing]{};LogEvent events[kEvRing]{};
};
// Controller roles: exactly one connected controller per role, distinct indices; otherwise that hand is not handled.
inline void resolveRoles(const int* deviceClass,const int* role,unsigned n,uint32_t out[2],int classController=2,int roleLeft=1,int roleRight=2){
 uint32_t found[2]={0xffffffffu,0xffffffffu};int cnt[2]={0,0};
 for(unsigned i=1;i<n;i++){if(deviceClass[i]!=classController)continue;int h=role[i]==roleLeft?0:role[i]==roleRight?1:-1;if(h>=0){found[h]=i;cnt[h]++;}}
 for(int h=0;h<2;h++)out[h]=cnt[h]==1?found[h]:0xffffffffu;
 if(out[0]!=0xffffffffu&&out[0]==out[1])out[0]=out[1]=0xffffffffu;
}

// ---- 1.0C.2 IPC session cursor (portable, used by the control program, unit-tested with the real driver ring code)
namespace ipc{
struct Cursor{uint32_t session=0;int64_t startUs=0;uint64_t ring=0,ev=0,lost=0,lostEv=0,foreign=0,resync=0;};
// New control session (call with the IPC mutex held): new generation, cursors at the CURRENT write positions, so rows
// written before this session (e.g. the 4096 poses of the previous control session) are never exported.
inline Cursor begin(Shared& s,int64_t nowUs){
 Cursor c;s.session=s.session+1;if(!s.session)s.session=1;s.sessionStartUs=nowUs;
 c.session=s.session;c.startUs=nowUs;c.ring=s.ringWrite;c.ev=s.eventWrite;return c;
}
// Pull new rows (mutex held). Rows of another session or older than the session start are counted, never exported.
inline void pull(const Shared& s,Cursor& c,std::vector<LogSample>& out,std::vector<LogEvent>& evs){
 uint64_t w=s.ringWrite;if(w<c.ring){c.ring=0;c.resync++;}               // IPC re-initialised from zero: read the new ring from its start
 if(w-c.ring>kRing){c.lost+=w-c.ring-kRing;c.ring=w-kRing;}
 for(;c.ring<w;c.ring++){const auto& x=s.ring[c.ring%kRing];if(x.session!=c.session||x.tUs<c.startUs){c.foreign++;continue;}out.push_back(x);}
 uint64_t we=s.eventWrite;if(we<c.ev){c.ev=0;c.resync++;}
 if(we-c.ev>kEvRing){c.lostEv+=we-c.ev-kEvRing;c.ev=we-kEvRing;}
 for(;c.ev<we;c.ev++){const auto& e=s.events[c.ev%kEvRing];if(e.session!=c.session||e.tUs<c.startUs){c.foreign++;continue;}evs.push_back(e);}
}
// Orphaned mapping (driver restart while the control window keeps the mapping open): previous owner cleaned up, or its
// process is gone. A live owner in this same process is a duplicate driver instance and is never taken over.
inline bool orphaned(const Shared& s,uint32_t myPid,bool ownerProcessAlive){
 if(s.magic!=kMagic||s.version!=kVersion)return false;          // foreign layout: never touch
 if(!s.ownerAlive)return true;                                  // clean Cleanup() of the previous driver
 if(s.ownerPid==myPid)return false;                             // second instance in the same SteamVR process
 return !ownerProcessAlive;                                     // previous vrserver crashed
}
}

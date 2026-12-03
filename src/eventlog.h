#pragma once
// L9 Touch Pro Fix 1.0C.5 - event capture logger (portable C++17, no OS calls, unit-tested).
// 1.0C.5 (review 021): (a) every driver DECISION is written to a separate decisions CSV with the estimator state
// (proposed vs applied correction, state before/after, hypotheses, harm bound, orientation cue), independent of capture
// coalescing and caps (its own bounded budget, drops counted); (b) coalescing keeps every decision row in the index and
// aggregates only repetitive guard/re-arm/dropout annotations (count + first/last time) instead of discarding them;
// (c) optional continuous full-rate recording (consent) in bounded chunks with a per-row count of samples lost before it;
// (d) sample rows carry the proposed correction, native-offset state, suspension flags and tracking epoch.
// 1.0C.3: optional extended
// telemetry columns (orientation, angular velocity, acceleration; zero unless the user enabled R), never used by decisions.
// (1.0C.2 notes follow.)
// 1.0C.2 (review 012/013/014): time-only diagnostics (duplicates/bursts/out-of-order) are aggregated into bounded
// time_summary rows instead of opening captures; the index is bounded (byte cap + per-capture coalesced-row cap,
// every dropped row counted and reported in a final session_summary row); start() no longer uses a reference that
// finalizeCovered() may erase (late events, caps); output stream failures are counted (io_errors), never silent.
// Captures 2 s before and 3 s after each event from the full-rate sample stream, per hand, without loss:
//  * pre-history is snapshotted at trigger time from a rolling buffer that keeps >= pre + margin;
//  * post samples are streamed as they arrive; rows carry the event id; dedupe only by sample sequence
//    within one capture (never by timestamp), so identical / interleaved timestamps of both hands survive;
//  * timestamps are integer microseconds of one monotonic clock (driver and control share steady_clock/QPC);
//  * every capture ends with an explicit status: complete, incomplete_no_data, truncated_shutdown,
//    truncated_cap, rejected_cap, coalesced; lost samples (ring overrun) are counted per capture;
//  * bounded memory (rolling buffer by time and count) and bounded output (events, bytes).
#include <cstdint>
#include <cstdio>
#include <string>
#include <vector>
#include <deque>
#include <ostream>
#include <algorithm>

constexpr uint32_t kEvTimeBit=16384;   // EV_TIME (filter): callback-time hygiene only, not a tracking event
struct LogSample{
 uint64_t seq=0;uint32_t handSeq=0;uint32_t session=0;int64_t tUs=0;float poseOffMs=0;   // session: control generation (1.0C.2)
 float raw[3]{},vel[3]{},corr[3]{};
 uint8_t hand=0,valid=0,reason=0,mode=0,flags=0; // flags: 1 corrections enabled, 2 passive/shadow, 4 velocity held, 8 extended telemetry
 float rot[4]{},angVel[3]{},acc[3]{};            // 1.0C.3 optional telemetry (w,x,y,z; rad/s; m/s^2), zero unless enabled
 float est[3]{};uint8_t nState=0,sflags=0;uint32_t epoch=0;   // 1.0C.5: proposed (estimate) correction, native state, sflags (1 world change, 2 suspended, 4 abstaining, 8 strong orientation cue, 16 joint-detection candidate, 32 MIMIC-veto candidate; 16/32 are shadow evidence of the OFF options), tracking epoch
};
struct LogEvent{
 uint64_t seq=0;int64_t tUs=0;uint32_t bits=0,reason=0,session=0;float corrBefore[3]{},corrAfter[3]{};
 uint8_t hand=0,source=0,shadow=0;float adbMag=0; // source: 0 driver, 1 user (E), 2 ADB logcat
 // 1.0C.5 decision telemetry (driver events): proposed correction (estimate), native state before/after, hypotheses
 float est[3]{};uint8_t stBefore=0,stAfter=0,nh=0,dflags=0;uint32_t epoch=0;float harm=0,angZ=0,angInn=0,angVec[3]{};   // dflags (decisions CSV ang_flags): 1 orientation cue valid, 2 strong, 4 abstaining, 8 freeze hold, 16 joint-detection candidate, 32 MIMIC-veto candidate
 float hw[4]{},hb[4][3]{},hsig[4]{},hro[4]{};
};
enum class CapStatus{Active,Complete,NoData,Shutdown,TruncCap,Rejected,Coalesced};
inline const char* capStatusName(CapStatus s){
 switch(s){case CapStatus::Active:return "pending";case CapStatus::Complete:return "complete";case CapStatus::NoData:return "incomplete_no_data";
  case CapStatus::Shutdown:return "truncated_shutdown";case CapStatus::TruncCap:return "truncated_cap";case CapStatus::Rejected:return "rejected_cap";case CapStatus::Coalesced:return "coalesced";}
 return "?";
}
inline std::string evBitsName(uint32_t b){
 static const char* n[]={"detect","stack","absorb","release","continue","creep","refine","block","return","guard","gapkeep","gaprelease","dropout","rearm","time","lowspeed","restore","abstain","angjump","rotreturn"};
 std::string s;for(int i=0;i<20;i++)if(b&(1u<<i)){if(!s.empty())s+='|';s+=n[i];}return s.empty()?"none":s;
}

// 1.0C.5: a decision changes or judges the estimate; guard/re-arm/dropout/time/lowspeed/angjump bits alone are annotations
constexpr uint32_t kDecisionBits=0xFFFFFFFFu&~(512u|4096u|8192u|16384u|32768u|262144u);
inline bool isDecision(uint32_t bits){return (bits&kDecisionBits)!=0;}
inline void fmtF(std::string& s,const char* f,double v){char b[48];std::snprintf(b,sizeof b,f,v);s+=b;}
inline std::string sampleCols(const LogSample& s){   // shared by event captures and the continuous stream
 std::string l;l.reserve(260);
 l+=std::to_string(s.seq);l+=',';l+=std::to_string(s.handSeq);l+=',';l+=std::to_string(s.tUs);l+=',';
 return l;
}
inline std::string sampleTail(const LogSample& s){
 std::string l;l.reserve(260);
 l+=std::to_string(s.hand);l+=',';l+=std::to_string(s.valid);l+=',';l+=std::to_string(s.mode);l+=',';
 l+=std::to_string(s.reason);l+=',';l+=std::to_string(s.flags);l+=',';fmtF(l,"%.4f",s.poseOffMs);
 for(int i=0;i<3;i++){l+=',';fmtF(l,"%.6f",s.raw[i]);}for(int i=0;i<3;i++){l+=',';fmtF(l,"%.5f",s.vel[i]);}for(int i=0;i<3;i++){l+=',';fmtF(l,"%.6f",s.corr[i]);}
 for(int i=0;i<4;i++){l+=',';fmtF(l,"%.5f",s.rot[i]);}for(int i=0;i<3;i++){l+=',';fmtF(l,"%.4f",s.angVel[i]);}for(int i=0;i<3;i++){l+=',';fmtF(l,"%.4f",s.acc[i]);}
 for(int i=0;i<3;i++){l+=',';fmtF(l,"%.6f",s.est[i]);}l+=',';l+=std::to_string(s.nState);l+=',';l+=std::to_string(s.sflags);l+=',';l+=std::to_string(s.epoch);
 return l;
}
constexpr const char* kSampleTailHeader="hand,valid,mode,reason,flags,pose_time_offset_ms,raw_x,raw_y,raw_z,vel_x,vel_y,vel_z,corr_x,corr_y,corr_z,rot_w,rot_x,rot_y,rot_z,angvel_x,angvel_y,angvel_z,acc_x,acc_y,acc_z,est_x,est_y,est_z,n_state,sflags,epoch";
// 1.0C.5 optional continuous full-rate recording (user consent): every sample of this control session, both hands, in
// chunked files of chunkBytes, at most maxBytes in total. Each row carries lost_before = samples lost (IPC ring overrun)
// since the previous written row; past the cap rows are counted (dropped), never silently missing.
class StreamRecorder{
 public:
 struct Config{size_t chunkBytes=64u<<20;uint64_t maxBytes=2048ull<<20;};
 using Opener=std::ostream*(*)(void* ctx,unsigned chunk);   // returns a stream (owned by the caller) or nullptr
 Config cfg;Opener open=nullptr;void* ctx=nullptr;std::ostream* cur=nullptr;unsigned chunk=0;size_t chunkUsed=0;
 uint64_t rows=0,bytes=0,dropped=0,lostPending=0,lostTotal=0,ioErrors=0;bool enabled=false,capped=false;
 StreamRecorder(){}
 explicit StreamRecorder(Config c):cfg(c){}
 void start(Opener o,void* c){open=o;ctx=c;enabled=true;}
 void stop(){if(cur)cur->flush();enabled=false;cur=nullptr;}
 void noteLost(uint64_t n){if(enabled){lostPending+=n;lostTotal+=n;}}
 void add(const LogSample& s){
  if(!enabled)return;
  if(capped||bytes>=cfg.maxBytes){if(!capped&&cur)cur->flush();capped=true;dropped++;return;}
  std::string l=sampleCols(s)+std::to_string(lostPending)+","+sampleTail(s)+"\n";
  if(!cur||chunkUsed+l.size()>cfg.chunkBytes){
   if(cur)cur->flush();cur=open?open(ctx,++chunk):nullptr;chunkUsed=0;
   if(!cur){ioErrors++;dropped++;return;}
   std::string h=std::string("seq,hand_seq,t_us,lost_before,")+kSampleTailHeader+"\n";(*cur)<<h;chunkUsed+=h.size();bytes+=h.size();
  }
  (*cur)<<l;if(!*cur){ioErrors++;cur->clear();}
  chunkUsed+=l.size();bytes+=l.size();rows++;lostPending=0;
 }
};

class EventLogger{
 public:
 struct Config{int64_t preUs=2000000,postUs=3000000,keepUs=6500000;size_t keepMax=8192;size_t maxEvents=300,maxBytes=50u<<20,maxActive=8;
  int64_t stallUs=1500000,maxCaptureUs=20000000,reorderUs=50000;bool coalesceDriver=true;
  size_t maxIndexBytes=8u<<20;uint32_t maxCoalescedRows=16;int64_t timeAggUs=10000000;size_t maxDecisionBytes=32u<<20;};
 struct Capture{uint32_t id=0;LogEvent ev;int64_t until=0,lastSampleWall=0;uint64_t lastSeq=0;bool any=false;
  size_t rows=0,pre=0,post=0,rowsHand[2]{};uint64_t lost=0;uint32_t coalesced=0;CapStatus st=CapStatus::Active;int64_t firstT=0,lastT=0;
  uint32_t guardsAgg=0,guardRows=0;int64_t guardFirst=0,guardLast=0;};   // 1.0C.5: repetitive guard annotations aggregated
 std::ostream& out;std::ostream& idx;Config cfg;
 std::ostream* dec=nullptr;size_t decBytes=0;uint64_t decRows=0,decDropped=0;StreamRecorder* stream=nullptr;   // 1.0C.5
 std::deque<LogSample> buf;std::vector<Capture> active;std::vector<Capture> done;   // done: finalized (for tests/status)
 uint32_t nextId=1;size_t bytes=0,events=0;uint64_t lostTotal=0,samplesSeen=0;int64_t newestT=0;bool haveT=false;bool closed=false;
 size_t idxBytes=0;uint64_t idxDropped=0,coalescedTotal=0,timeTotal=0,ioErrors=0,foreign=0,guardAggTotal=0;
 struct TimeAgg{uint64_t n=0;int64_t first=0,last=0;uint8_t shadow=0;};TimeAgg ta[2];
 EventLogger(std::ostream& o,std::ostream& i,Config c):out(o),idx(i),cfg(c){
  write(out,std::string("event_id,seq,hand_seq,t_us,t_rel_ms,")+kSampleTailHeader+"\n",true);
  writeIdx("event_id,status,source,shadow,bits,hand,trigger_seq,trigger_t_us,reason,corr_before_x,corr_before_y,corr_before_z,corr_after_x,corr_after_y,corr_after_z,adb_mag_m,rows,pre_rows,post_rows,rows_L,rows_R,lost_samples,coalesced_events,first_t_us,last_t_us,guard_annotations_aggregated,guard_first_t_us,guard_last_t_us\n",true);
 }
 // 1.0C.5: decisions CSV (one row per driver decision, never coalesced away)
 void setDecisions(std::ostream* d){dec=d;if(dec){std::string h="decision_row,capture_id,seq,t_us,hand,shadow,bits,reason,state_before,state_after,proposed_x,proposed_y,proposed_z,applied_before_x,applied_before_y,applied_before_z,applied_after_x,applied_after_y,applied_after_z,harm_bound_m,epoch,n_hyp";
  for(int k=0;k<4;k++){std::string K=std::to_string(k);h+=",h"+K+"_w,h"+K+"_bx,h"+K+"_by,h"+K+"_bz,h"+K+"_sigma_m,h"+K+"_rot_deg";}
  h+=",ang_z,ang_innov_deg,ang_x_deg,ang_y_deg,ang_z_deg,ang_flags,logged_as\n";(*dec)<<h;decBytes+=h.size();}}
 void setStream(StreamRecorder* r){stream=r;}
 // ---- inputs
 void addSample(const LogSample& s,int64_t wallUs){
  if(closed)return;samplesSeen++;if(stream)stream->add(s);
  if(!haveT||s.tUs>newestT){newestT=s.tUs;haveT=true;}
  buf.push_back(s);
  while(!buf.empty()&&(buf.size()>cfg.keepMax||newestT-buf.front().tUs>cfg.keepUs))buf.pop_front();
  for(auto& c:active)if(c.st==CapStatus::Active){c.lastSampleWall=wallUs;if(s.tUs<=c.until)emit(c,s);}
  finalizeCovered();
 }
 void noteLost(uint64_t n){lostTotal+=n;for(auto& c:active)c.lost+=n;if(stream)stream->noteLost(n);}
 // Driver/ADB event. Returns capture id (new or the one it was coalesced into), 0 if rejected.
 uint32_t addEvent(const LogEvent& e,int64_t wallUs){
  if(closed)return 0;
  if(e.source==0&&(e.bits&kEvTimeBit)&&!(e.bits&~kEvTimeBit)){noteTime(e.hand,e.tUs,1,e.shadow);return 0;}   // aggregated, not a capture
  if(cfg.coalesceDriver&&e.source!=1){
   for(auto& c:active)if(c.st==CapStatus::Active&&c.ev.source!=1&&c.ev.hand==e.hand&&e.tUs<=c.until){
    c.coalesced++;coalescedTotal++;c.until=std::min(c.ev.tUs+cfg.maxCaptureUs,std::max(c.until,e.tUs+cfg.postUs));
    Capture tmp;tmp.id=nextId++;tmp.ev=e;tmp.st=CapStatus::Coalesced;
    // 1.0C.5: decisions always get their index row; repetitive annotations past the cap are aggregated in the parent row
    if(e.source==0&&!isDecision(e.bits)&&c.guardRows>=cfg.maxCoalescedRows){if(!c.guardsAgg)c.guardFirst=e.tUs;c.guardsAgg++;c.guardLast=e.tUs;guardAggTotal++;}
    else{if(e.source==0&&!isDecision(e.bits))c.guardRows++;indexRow(tmp,c.id);}
    decisionRow(e,c.id,"coalesced");
    if(done.size()<4096)done.push_back(tmp);return c.id;
   }
  }
  uint32_t id=start(e,wallUs);if(e.source==0)decisionRow(e,id?id:0,id?"capture":"rejected");return id;
 }
 uint32_t markUser(int64_t tUs,int64_t wallUs){LogEvent e;e.tUs=tUs;e.source=1;e.hand=255;return start(e,wallUs);}
 // Time-hygiene diagnostics (duplicates, bursts, out-of-order callbacks): counted per hand, one bounded
 // time_summary index row per hand every timeAggUs (and at shutdown). Nothing is lost: totals in session_summary.
 void noteTime(uint8_t hand,int64_t tUs,uint64_t n,uint8_t shadow=0){
  if(closed||hand>1||!n)return;auto& a=ta[hand];if(!a.n)a.first=tUs;a.n+=n;a.last=std::max(a.last,tUs);a.shadow=shadow;timeTotal+=n;
  if(a.last-a.first>=cfg.timeAggUs)flushTime(hand);
 }
 void noteForeign(uint64_t n){foreign+=n;}   // samples/events of another control session (never exported)
 // ---- time passing without data (stall) and shutdown
 void tick(int64_t wallUs){
  for(auto& c:active)if(c.st==CapStatus::Active&&wallUs-c.lastSampleWall>cfg.stallUs&&(!haveT||newestT<c.until))c.st=CapStatus::NoData;
  finalize();
 }
 void shutdown(){
  if(closed)return;
  for(auto& c:active)if(c.st==CapStatus::Active)c.st=CapStatus::Shutdown;finalize();flushTime(0);flushTime(1);
  // final accounting row (always written): rows dropped by the index cap, aggregated time events, lost samples, I/O errors
  if(dec)dec->flush();
  std::string det="index_rows_dropped="+std::to_string(idxDropped)+";guard_annotations_aggregated="+std::to_string(guardAggTotal)+";decision_rows="+std::to_string(decRows)+";decision_rows_dropped="+std::to_string(decDropped)
   +";time_events="+std::to_string(timeTotal)+";foreign_rows="+std::to_string(foreign)+";io_errors="+std::to_string(ioErrors+(out.fail()?1:0)+(stream?stream->ioErrors:0));
  if(stream)det+=";stream_rows="+std::to_string(stream->rows)+";stream_bytes="+std::to_string(stream->bytes)+";stream_chunks="+std::to_string(stream->chunk)+";stream_dropped="+std::to_string(stream->dropped)+";stream_lost="+std::to_string(stream->lostTotal);
  std::string l=std::to_string(nextId++)+",session_summary,control,0,"+det+",-,0,"+std::to_string(newestT)+",0,0,0,0,0,0,0,0,"
   +std::to_string(samplesSeen)+",0,0,0,0,"+std::to_string(lostTotal)+","+std::to_string(coalescedTotal)+",0,0,0,0,0\n";
  idx<<l;idx.flush();out.flush();if(!idx)ioErrors++;closed=true;
 }
 size_t activeCount()const{size_t n=0;for(auto& c:active)if(c.st==CapStatus::Active)n++;return n;}
 const Capture* find(uint32_t id)const{for(auto& c:done)if(c.id==id)return &c;for(auto& c:active)if(c.id==id)return &c;return nullptr;}
 private:
 static void fmt(std::string& s,const char* f,double v){char b[48];std::snprintf(b,sizeof b,f,v);s+=b;}
 bool write(std::ostream& o,const std::string& s,bool force=false){
  if(!force&&bytes+s.size()>cfg.maxBytes)return false;o<<s;if(!o){ioErrors++;o.clear();}bytes+=s.size();return true;
 }
 bool writeIdx(const std::string& s,bool force){
  if(!force&&idxBytes+s.size()>cfg.maxIndexBytes){idxDropped++;return false;}
  idx<<s;if(!idx){ioErrors++;idx.clear();}idxBytes+=s.size();return true;
 }
 void flushTime(int h){
  auto& a=ta[h];if(!a.n)return;
  std::string l=std::to_string(nextId++)+",time_summary,driver,"+std::to_string(a.shadow)+",time,"+(h?"R":"L")+",0,"+std::to_string(a.first)+",0,0,0,0,0,0,0,0,0,0,0,0,0,0,"
   +std::to_string(a.n)+","+std::to_string(a.first)+","+std::to_string(a.last)+",0,0,0\n";
  writeIdx(l,false);a=TimeAgg{};
 }
 uint32_t start(const LogEvent& e,int64_t wallUs){
  Capture c;c.id=nextId++;c.ev=e;c.until=e.tUs+cfg.postUs;c.lastSampleWall=wallUs;
  if(events>=cfg.maxEvents||bytes>=cfg.maxBytes||activeCount()>=cfg.maxActive){c.st=CapStatus::Rejected;indexRow(c);done.push_back(c);return 0;}
  events++;
  if(e.source==1){indexRow(c);idx.flush();}       // durable acknowledgement of a user mark before any data
  // snapshot pre-history now (buffer keeps pre + margin), in sequence order
  std::vector<const LogSample*> pre;for(auto& s:buf)if(s.tUs>=e.tUs-cfg.preUs&&s.tUs<=c.until)pre.push_back(&s);
  std::sort(pre.begin(),pre.end(),[](const LogSample* a,const LogSample* b){return a->seq<b->seq;});
  active.push_back(c);uint32_t id=c.id;
  {Capture& a=active.back();for(auto* s:pre)emit(a,*s);}
  finalizeCovered();   // may complete and erase this capture (late event): only the id is used afterwards
  return id;
 }
 void emit(Capture& c,const LogSample& s){
  if(c.st!=CapStatus::Active)return;
  if(c.any&&s.seq<=c.lastSeq)return;               // dedupe by sequence inside one capture only
  if(s.tUs<c.ev.tUs-cfg.preUs)return;
  std::string l;l.reserve(300);
  l+=std::to_string(c.id);l+=',';l+=sampleCols(s);fmt(l,"%.3f",(s.tUs-c.ev.tUs)/1000.0);l+=',';l+=sampleTail(s);l+='\n';
  if(!write(out,l)){c.st=CapStatus::TruncCap;return;}
  c.any=true;c.lastSeq=s.seq;c.rows++;if(s.tUs<c.ev.tUs)c.pre++;else c.post++;if(s.hand<2)c.rowsHand[s.hand]++;
  if(c.rows==1||s.tUs<c.firstT){c.firstT=s.tUs;}
  if(s.tUs>c.lastT){c.lastT=s.tUs;}
 }
 void decisionRow(const LogEvent& e,uint32_t cap,const char* how){
  if(!dec||e.source!=0||!isDecision(e.bits))return;
  std::string l;l.reserve(600);
  l+=std::to_string(decRows+decDropped+1);l+=',';l+=std::to_string(cap);l+=',';l+=std::to_string(e.seq);l+=',';l+=std::to_string(e.tUs);l+=',';l+=e.hand?"R":"L";l+=',';l+=std::to_string(e.shadow);l+=',';
  l+=evBitsName(e.bits);l+=',';l+=std::to_string(e.reason);l+=',';l+=std::to_string(e.stBefore);l+=',';l+=std::to_string(e.stAfter);
  for(int i=0;i<3;i++){l+=',';fmt(l,"%.6f",e.est[i]);}for(int i=0;i<3;i++){l+=',';fmt(l,"%.6f",e.corrBefore[i]);}for(int i=0;i<3;i++){l+=',';fmt(l,"%.6f",e.corrAfter[i]);}
  l+=',';fmt(l,"%.5f",e.harm);l+=',';l+=std::to_string(e.epoch);l+=',';l+=std::to_string(e.nh);
  for(int k=0;k<4;k++){l+=',';fmt(l,"%.4f",e.hw[k]);for(int i=0;i<3;i++){l+=',';fmt(l,"%.5f",e.hb[k][i]);}l+=',';fmt(l,"%.5f",e.hsig[k]);l+=',';fmt(l,"%.2f",e.hro[k]);}
  l+=',';fmt(l,"%.3f",e.angZ);l+=',';fmt(l,"%.3f",e.angInn);for(int i=0;i<3;i++){l+=',';fmt(l,"%.3f",e.angVec[i]);}l+=',';l+=std::to_string(e.dflags);l+=',';l+=how;l+='\n';
  if(decBytes+l.size()>cfg.maxDecisionBytes){decDropped++;return;}
  (*dec)<<l;if(!*dec){ioErrors++;dec->clear();}decBytes+=l.size();decRows++;
 }
 void finalizeCovered(){for(auto& c:active)if(c.st==CapStatus::Active&&haveT&&newestT>c.until+cfg.reorderUs)c.st=CapStatus::Complete;finalize();}
 void finalize(){
  bool any=false;
  for(size_t i=0;i<active.size();){
   if(active[i].st==CapStatus::Active){i++;continue;}
   indexRow(active[i]);done.push_back(active[i]);active.erase(active.begin()+i);any=true;
  }
  if(any){out.flush();idx.flush();}
  if(done.size()>4096)done.erase(done.begin(),done.begin()+2048);
 }
 void indexRow(const Capture& c,uint32_t into=0){
  std::string l;const auto& e=c.ev;
  l+=std::to_string(c.id);l+=',';l+=capStatusName(c.st);if(into){l+=":into_";l+=std::to_string(into);}
  l+=',';l+=e.source==0?"driver":e.source==1?"user":"adb";l+=',';l+=std::to_string(e.shadow);l+=',';l+=evBitsName(e.bits);
  l+=',';l+=e.hand==255?"-":(e.hand?"R":"L");l+=',';l+=std::to_string(e.seq);l+=',';l+=std::to_string(e.tUs);l+=',';l+=std::to_string(e.reason);
  for(int i=0;i<3;i++){l+=',';fmt(l,"%.6f",e.corrBefore[i]);}for(int i=0;i<3;i++){l+=',';fmt(l,"%.6f",e.corrAfter[i]);}
  l+=',';fmt(l,"%.4f",e.adbMag);
  l+=',';l+=std::to_string(c.rows);l+=',';l+=std::to_string(c.pre);l+=',';l+=std::to_string(c.post);l+=',';l+=std::to_string(c.rowsHand[0]);l+=',';l+=std::to_string(c.rowsHand[1]);
  l+=',';l+=std::to_string(c.lost);l+=',';l+=std::to_string(c.coalesced);l+=',';l+=std::to_string(c.firstT);l+=',';l+=std::to_string(c.lastT);
  l+=',';l+=std::to_string(c.guardsAgg);l+=',';l+=std::to_string(c.guardFirst);l+=',';l+=std::to_string(c.guardLast);l+='\n';
  writeIdx(l,c.ev.source==1||(into==0&&c.st!=CapStatus::Rejected));   // captures (<= maxEvents) and user marks always; coalesced/rejected rows capped
 }
};

#pragma once
// Unit tests of the real EventLogger (used by Linux check and Windows test.exe).
#include "eventlog.h"
#include <sstream>
#include <set>
#include <map>
#include <cstdlib>
#include <random>
namespace evtest{
struct Rows{std::map<uint32_t,std::vector<std::vector<std::string>>> byEvent;std::map<uint32_t,std::vector<std::string>> idxLast;};
inline std::vector<std::string> split(const std::string& l){std::vector<std::string> f;std::string c;for(char ch:l){if(ch==','){f.push_back(c);c.clear();}else c+=ch;}f.push_back(c);return f;}
inline Rows parse(const std::string& samples,const std::string& index){
 Rows r;std::istringstream a(samples),b(index);std::string l;std::getline(a,l);
 while(std::getline(a,l)){auto f=split(l);r.byEvent[(uint32_t)std::stoul(f[0])].push_back(f);}
 std::getline(b,l);while(std::getline(b,l)){auto f=split(l);r.idxLast[(uint32_t)std::stoul(f[0])]=f;}
 return r;
}
// two hands at hz each, interleaved with identical timestamps when same=true
struct Stream{uint64_t seq=0;uint32_t hs[2]{};int64_t t0;double hz;bool same;Stream(int64_t t,double h,bool s):t0(t),hz(h),same(s){}
 std::vector<LogSample> until(int64_t& cur,int64_t endUs){std::vector<LogSample> v;int64_t step=int64_t(1e6/hz);
  while(cur<endUs){for(int h=0;h<2;h++){LogSample s;s.seq=++seq;s.handSeq=++hs[h];s.hand=h;s.valid=1;s.tUs=cur+(same?0:h*(step/2));s.raw[0]=float(h)+float((cur-t0)*1e-9);v.push_back(s);}cur+=step;}
  return v;}
};
inline int run(void(*req)(bool,const char*)){
 int n=0;auto R=[&](bool x,const char* m){req(x,m);n++;};
 const int64_t T0=2592000000000LL;   // 30 days of uptime in microseconds
 { // 1: single user event, 90 Hz both hands, precise timestamps at long uptime
  std::ostringstream o,i;EventLogger L(o,i,{});Stream S(T0,90,true);int64_t cur=T0;
  for(auto& s:S.until(cur,T0+4000000))L.addSample(s,s.tUs);
  uint32_t id=L.markUser(cur,cur);R(id==1,"user event id");
  R(i.str().find("1,pending,user")!=std::string::npos,"E durable ack row written before data");
  for(auto& s:S.until(cur,cur+3200000))L.addSample(s,s.tUs);
  auto* c=L.find(id);R(c&&c->st==CapStatus::Complete,"capture complete");
  R(c->rowsHand[0]>=448&&c->rowsHand[0]<=452&&c->rowsHand[1]>=448&&c->rowsHand[1]<=452,"~450 rows per hand (2 s pre + 3 s post @90 Hz)");
  R(c->pre>=358&&c->pre<=362,"pre-history kept (2 s both hands)");
  auto r=parse(o.str(),i.str());bool exact=true;for(auto& f:r.byEvent[id]){int64_t t=std::stoll(f[3]);if((t-T0)%11111!=0)exact=false;}
  R(exact,"integer microsecond timestamps exact at 30-day uptime");
  std::set<std::string> seqs;for(auto& f:r.byEvent[id])seqs.insert(f[1]);R(seqs.size()==r.byEvent[id].size(),"no duplicate sequence within a capture");
  R(r.idxLast[id][1]=="complete","index final status complete");
 }
 { // 2: overlapping events 0.5 s apart, both get full windows (no silent dedupe across captures)
  std::ostringstream o,i;EventLogger L(o,i,{});Stream S(T0,90,true);int64_t cur=T0;
  for(auto& s:S.until(cur,T0+3000000))L.addSample(s,s.tUs);
  uint32_t a=L.markUser(cur,cur);for(auto& s:S.until(cur,cur+500000))L.addSample(s,s.tUs);
  uint32_t b=L.markUser(cur,cur);for(auto& s:S.until(cur,cur+3500000))L.addSample(s,s.tUs);
  auto* ca=L.find(a);auto* cb=L.find(b);
  R(ca&&cb&&ca->st==CapStatus::Complete&&cb->st==CapStatus::Complete,"overlapping captures complete");
  R(ca->rows>=896&&ca->rows<=904&&cb->rows>=896&&cb->rows<=904,"each overlapping capture has ~900 rows");
 }
 { // 3: out-of-order timestamps across hands and identical timestamps: nothing lost (dedupe is by seq)
  std::ostringstream o,i;EventLogger L(o,i,{});int64_t t=T0;uint64_t seq=0;std::vector<LogSample> v;
  for(int k=0;k<900;k++){LogSample a;a.seq=++seq;a.hand=0;a.tUs=t;LogSample b;b.seq=++seq;b.hand=1;b.tUs=t-300;v.push_back(a);v.push_back(b);t+=11111;}
  for(int k=0;k<360;k++)L.addSample(v[k],v[k].tUs);
  uint32_t id=L.markUser(v[359].tUs,v[359].tUs);
  for(size_t k=360;k<v.size();k++)L.addSample(v[k],v[k].tUs);
  auto* c=L.find(id);long d=(long)c->rowsHand[0]-(long)c->rowsHand[1];R(c&&(d>=-1&&d<=1)&&c->rowsHand[0]>=440&&c->rowsHand[1]>=440,"interleaved/out-of-order hand timestamps all captured");
 }
 { // 4: ring overrun is reported, no data stall, user E then Q (shutdown)
  std::ostringstream o,i;EventLogger L(o,i,{});Stream S(T0,90,true);int64_t cur=T0;
  for(auto& s:S.until(cur,T0+2500000))L.addSample(s,s.tUs);
  uint32_t a=L.markUser(cur,cur);L.noteLost(37);for(auto& s:S.until(cur,cur+3200000))L.addSample(s,s.tUs);
  auto* ca=L.find(a);R(ca&&ca->lost==37,"lost samples counted in capture");
  uint32_t b=L.markUser(cur,cur);L.tick(cur+1000000);R(L.find(b)->st==CapStatus::Active,"not stalled yet");
  L.tick(cur+1600000);R(L.find(b)->st==CapStatus::NoData,"no fresh data -> incomplete_no_data");
  for(auto& s:S.until(cur,cur+200000))L.addSample(s,s.tUs);
  uint32_t c=L.markUser(cur,cur);L.shutdown();auto r=parse(o.str(),i.str());
  R(r.idxLast[c][1]=="truncated_shutdown"&&L.find(c)->pre>0,"E then Q: shutdown status with pre-history flushed");
 }
 { // 5: caps (events and bytes) are explicit
  std::ostringstream o,i;EventLogger::Config cf;cf.maxEvents=2;EventLogger L(o,i,cf);Stream S(T0,90,true);int64_t cur=T0;
  for(auto& s:S.until(cur,T0+2500000))L.addSample(s,s.tUs);
  L.markUser(cur,cur);L.markUser(cur,cur);uint32_t z=L.markUser(cur,cur);R(z==0,"third event rejected by cap");
  auto r=parse(o.str(),i.str());bool rej=false;for(auto& kv:r.idxLast)if(kv.second[1]=="rejected_cap")rej=true;R(rej,"rejected_cap row recorded");
  std::ostringstream o2,i2;EventLogger::Config c2;c2.maxBytes=20000;EventLogger L2(o2,i2,c2);int64_t cur2=T0;Stream S2(T0,90,true);
  for(auto& s:S2.until(cur2,T0+2500000))L2.addSample(s,s.tUs);uint32_t q=L2.markUser(cur2,cur2);for(auto& s:S2.until(cur2,cur2+3200000))L2.addSample(s,s.tUs);
  R(L2.find(q)->st==CapStatus::TruncCap&&o2.str().size()<=20000+400,"byte cap -> truncated_cap, output bounded");
 }
 { // 6: driver events every pose for 1 s are coalesced into one capture (recorded, not silently dropped)
  std::ostringstream o,i;EventLogger L(o,i,{});Stream S(T0,90,true);int64_t cur=T0;
  for(auto& s:S.until(cur,T0+2500000))L.addSample(s,s.tUs);
  uint32_t first=0;for(int k=0;k<90;k++){LogEvent e;e.tUs=cur;e.hand=0;e.bits=16;uint32_t id=L.addEvent(e,cur);if(!first)first=id;R(id==first,"coalesced into the same capture");
   for(auto& s:S.until(cur,cur+11111))L.addSample(s,s.tUs);}
  for(auto& s:S.until(cur,cur+3200000))L.addSample(s,s.tUs);
  auto* c=L.find(first);R(c&&c->st==CapStatus::Complete&&c->coalesced==89,"89 coalesced events counted");
  R(c->rows>=1080,"capture extended to cover all coalesced events (+3 s after the last)");
  // a different hand starts its own capture
  LogEvent e2;e2.tUs=cur;e2.hand=1;uint32_t id2=L.addEvent(e2,cur);R(id2!=first,"other hand gets its own capture");
 }
 // ================= 1.0C.2 (reviews 012/013/014) =================
 { // 7: late event (older than the retained window): start() must not use a capture finalizeCovered() erased
  std::ostringstream o,i;EventLogger L(o,i,{});Stream S(T0,288,true);int64_t cur=T0;
  for(auto& s:S.until(cur,T0+9000000))L.addSample(s,s.tUs);
  LogEvent e;e.tUs=cur-4000000;e.hand=0;e.bits=1;uint32_t id=L.addEvent(e,cur);
  auto* c=L.find(id);R(id!=0&&c&&c->st!=CapStatus::Active,"late event: valid id, finalized immediately (no dangling reference)");
  R(L.activeCount()==0,"late event: nothing left active");
  // a burst of late events and an over-cap event in the same call sequence
  EventLogger::Config cf;cf.maxEvents=3;std::ostringstream o2,i2;EventLogger L2(o2,i2,cf);int64_t c2=T0;Stream S2(T0,288,true);
  for(auto& s:S2.until(c2,T0+9000000))L2.addSample(s,s.tUs);
  uint32_t ids[5];for(int k=0;k<5;k++){LogEvent q;q.tUs=c2-4000000-k*1000;q.hand=uint8_t(k&1);q.bits=1;q.source=2;ids[k]=L2.addEvent(q,c2);}
  R(ids[0]&&ids[1]&&ids[2]&&!ids[3]&&!ids[4],"late events: cap applied after three captures");
 }
 { // 8: 13,000 time-only driver events (real capture a historical session count) open no capture; bounded index; totals kept
  std::ostringstream o,i;EventLogger L(o,i,{});Stream S(T0,288,true);int64_t cur=T0;uint64_t k=0;
  while(cur<T0+100000000){for(auto& s:S.until(cur,cur+7700)){L.addSample(s,s.tUs);}LogEvent e;e.tUs=cur;e.hand=uint8_t(k&1);e.bits=kEvTimeBit;e.shadow=1;L.addEvent(e,cur);k++;}
  L.shutdown();auto r=parse(o.str(),i.str());
  size_t ts=0,caps=0;for(auto& kv:r.idxLast){if(kv.second[1]=="time_summary")ts++;else if(kv.second[1]!="session_summary")caps++;}
  R(L.events==0&&caps==0&&o.str().find('\n')==o.str().size()-1,"time-only events open no capture and write no sample rows");
  R(ts>=20&&ts<=24,"time diagnostics aggregated into ~1 row per hand per 10 s");
  uint64_t sum=0;for(auto& kv:r.idxLast)if(kv.second[1]=="time_summary")sum+=std::stoull(kv.second[22]);
  R(sum==k&&L.timeTotal==k,"aggregated time events: totals exact, nothing lost");
  R(i.str().find("session_summary")!=std::string::npos&&i.str().find("time_events="+std::to_string(k))!=std::string::npos,"session_summary reports aggregated totals");
 }
 { // 1.0C.5 9b: every decision gets its index row and a decisions-CSV row with the estimator state, even when coalesced
  std::ostringstream o,i,d;EventLogger L(o,i,{});L.setDecisions(&d);Stream S(T0,288,true);int64_t cur=T0;
  for(auto& s:S.until(cur,T0+2500000))L.addSample(s,s.tUs);
  uint32_t first=0;for(int k=0;k<100;k++){LogEvent e;e.tUs=cur;e.hand=0;e.shadow=1;e.bits=k%2?64:(512|131072);e.est[0]=.1f;e.stBefore=1;e.stAfter=2;e.nh=2;e.hw[0]=.6f;e.hw[1]=.4f;e.hb[1][0]=-.05f;e.harm=.07f;e.angZ=4.5f;
   uint32_t id=L.addEvent(e,cur);if(!first)first=id;for(auto& s:S.until(cur,cur+3472))L.addSample(s,s.tUs);
   LogEvent g;g.tUs=cur;g.hand=0;g.bits=512;L.addEvent(g,cur);}
  for(auto& s:S.until(cur,cur+3200000))L.addSample(s,s.tUs);L.shutdown();
  auto r=parse(o.str(),i.str());size_t dec=0;for(auto& kv:r.idxLast)if(kv.second[1].rfind("coalesced",0)==0&&kv.second[4]!="guard")dec++;
  std::istringstream ds(d.str());std::string l;std::getline(ds,l);size_t rows=0;bool ok=true;while(std::getline(ds,l)){auto f=split(l);rows++;if(f.size()!=53||f[8]!="1"||f[9]!="2"||f[21]!="2"||f[22]!="0.6000"||f[28]!="0.4000"||f[29]!="-0.05000"||(f[52]!="coalesced"&&f[52]!="capture"))ok=false;}
  R(dec==99&&rows==100&&ok&&L.decRows==100&&L.decDropped==0,"all 100 decisions indexed (none capped) and in the decisions CSV with state, hypotheses, harm and cue");
  R(i.str().find("decision_rows=100;decision_rows_dropped=0")!=std::string::npos,"session_summary reports decision rows");
  R(d.str().find("detect")==std::string::npos&&d.str().find(",guard,")==std::string::npos,"pure guard annotations are not decision rows");
 }
 { // 1.0C.5 9c: continuous recording: chunks, cap, lost samples marked on the next row, nothing silent
  struct Sink{std::vector<std::ostringstream*> v;~Sink(){for(auto* x:v)delete x;}};Sink sink;
  StreamRecorder::Config sc;sc.chunkBytes=20000;sc.maxBytes=200000;StreamRecorder rec(sc);
  rec.start([](void* c,unsigned){auto* k=static_cast<Sink*>(c);k->v.push_back(new std::ostringstream());return (std::ostream*)k->v.back();},&sink);
  std::ostringstream o,i;EventLogger L(o,i,{});L.setStream(&rec);Stream S(T0,288,true);int64_t cur=T0;
  auto v=S.until(cur,T0+1000000);for(size_t k=0;k<v.size();k++){if(k==100)L.noteLost(7);L.addSample(v[k],v[k].tUs);}
  size_t total=0;bool hdr=true;std::string lostCell;for(auto* x:sink.v){std::istringstream in(x->str());std::string l;std::getline(in,l);if(l.rfind("seq,hand_seq,t_us,lost_before",0)!=0)hdr=false;while(std::getline(in,l)){total++;auto f=split(l);if(f[0]==std::to_string(v[100].seq))lostCell=f[3];}}
  R(hdr&&sink.v.size()>=2&&rec.chunk==sink.v.size(),"continuous recording: chunked files, header in each");
  R(total+rec.dropped==v.size()&&rec.rows==total,"continuous recording: every sample written or counted as dropped (cap)");
  R(lostCell=="7"&&rec.lostTotal==7,"continuous recording: ring loss marked on the next written row");
  StreamRecorder::Config big;StreamRecorder rec2(big);Sink s2;rec2.start([](void* c,unsigned){auto* k=static_cast<Sink*>(c);k->v.push_back(new std::ostringstream());return (std::ostream*)k->v.back();},&s2);
  for(auto& x:v)rec2.add(x);R(rec2.dropped==0&&rec2.rows==v.size(),"continuous recording under the cap: no drops");
 }
 { // 9: coalesced index rows capped per capture; parent keeps the exact count; real events still start captures
  std::ostringstream o,i;EventLogger L(o,i,{});Stream S(T0,288,true);int64_t cur=T0;
  for(auto& s:S.until(cur,T0+2500000))L.addSample(s,s.tUs);
  uint32_t first=0;for(int k=0;k<500;k++){LogEvent e;e.tUs=cur;e.hand=0;e.bits=512;uint32_t id=L.addEvent(e,cur);if(!first)first=id;for(auto& s:S.until(cur,cur+3472))L.addSample(s,s.tUs);}   // 1.0C.5: repeated guard annotations
  for(auto& s:S.until(cur,cur+3200000))L.addSample(s,s.tUs);
  auto r=parse(o.str(),i.str());size_t co=0;for(auto& kv:r.idxLast)if(kv.second[1].rfind("coalesced",0)==0)co++;
  auto* c=L.find(first);R(c&&c->coalesced==499&&co==16&&c->guardsAgg==499-16&&L.guardAggTotal==499-16&&r.idxLast[first][25]==std::to_string(499-16),"repeated guard annotations: 16 rows, the rest aggregated (count, first/last) in the parent row");
  R(r.idxLast[first][22]=="499","parent index row carries the coalesced total");
 }
 { // 10: index byte cap -> rows counted as dropped, final session_summary always written
  std::ostringstream o,i;EventLogger::Config cf;cf.maxIndexBytes=600;cf.maxEvents=1000;EventLogger L(o,i,cf);Stream S(T0,288,true);int64_t cur=T0;
  for(auto& s:S.until(cur,T0+2500000))L.addSample(s,s.tUs);
  for(int k=0;k<40;k++){LogEvent e;e.tUs=cur;e.hand=uint8_t(k&1);e.bits=kEvTimeBit;L.addEvent(e,cur);L.noteTime(uint8_t(k&1),cur+k*11000000LL,5);}
  L.shutdown();R(L.idxDropped>0&&i.str().find("session_summary")!=std::string::npos&&i.str().find("index_rows_dropped="+std::to_string(L.idxDropped))!=std::string::npos,"index cap: drops counted and reported");
 }
 { // 11: output stream failure is counted and reported (never silent)
  struct FailBuf:std::streambuf{int overflow(int)override{return EOF;}std::streamsize xsputn(const char*,std::streamsize)override{return 0;}};
  FailBuf fb;std::ostream bad(&fb);std::ostringstream i;EventLogger L(bad,i,{});Stream S(T0,90,true);int64_t cur=T0;
  for(auto& s:S.until(cur,T0+2500000))L.addSample(s,s.tUs);uint32_t id=L.markUser(cur,cur);for(auto& s:S.until(cur,cur+3200000))L.addSample(s,s.tUs);
  L.shutdown();R(id&&L.ioErrors>0&&i.str().find("io_errors=0")==std::string::npos,"sample stream failure counted in io_errors");
 }
 { // 12: both hands, identical timestamps, 288 Hz with 22% bursts, E and two driver events: all complete, exact rows
  std::ostringstream o,i;EventLogger L(o,i,{});int64_t t=T0;uint64_t seq=0;uint32_t hs[2]{};std::vector<LogSample> v;std::mt19937 g(5);std::uniform_real_distribution<double> u(0,1);
  while(t<T0+12000000){for(int h=0;h<2;h++){LogSample s;s.seq=++seq;s.handSeq=++hs[h];s.hand=uint8_t(h);s.tUs=t;v.push_back(s);}t+=u(g)<.22?60:3400;}
  size_t k=0;for(;v[k].tUs<T0+4000000;k++)L.addSample(v[k],v[k].tUs);
  uint32_t a=L.markUser(v[k].tUs,v[k].tUs);LogEvent e;e.tUs=v[k].tUs;e.hand=0;e.bits=1;uint32_t b=L.addEvent(e,v[k].tUs);e.hand=1;e.bits=8;uint32_t c=L.addEvent(e,v[k].tUs);
  for(;k<v.size();k++)L.addSample(v[k],v[k].tUs);
  size_t expect=0;for(auto& s:v)if(s.tUs>=v[0].tUs&&s.tUs>=e.tUs-2000000&&s.tUs<=e.tUs+3000000)expect++;
  auto* A=L.find(a);auto* B=L.find(b);auto* C=L.find(c);
  R(A&&B&&C&&A->st==CapStatus::Complete&&B->st==CapStatus::Complete&&C->st==CapStatus::Complete,"288 Hz bursts: user + L + R captures complete");
  R(A->rows==expect&&B->rows==expect&&C->rows==expect,"288 Hz bursts: every sample in [t-2 s, t+3 s] exported once per capture");
 }

 return n;
}
}

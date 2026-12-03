#pragma once
// L9 Touch Pro Fix 1.0C (Claude candidate) - per-hand positional fault estimator.
// Pure maths: no Windows/OpenVR calls, no allocation, fixed-size buffers.
// Units: metres, metres/second, milliseconds (t). Driver space (same as vecPosition).
//
// Model:   raw(t) = true(t) + bias(t) + noise.   Output = raw + correction, correction = -bias_estimate.
// Evidence: innovation r = (raw_k - raw_{k-1}) - trapezoid(velocity) * dt. Reported velocity is not
//           finite-differenced from the faulty position (v07 CSV: 11 cm in 14 ms passed the 2 m/s gate).
// Principle (asymmetric evidence): increasing |correction| needs the same strong evidence as 0.9;
//           moving the correction back towards zero (native recovery) needs moderate, coherent evidence,
//           because the worst case of releasing is the native SteamVR behaviour.
// Retained from 0.9: same-callback instant correction, 120 ms coherent window, anchor consensus,
//           0.8 recovery guard after invalid/frame change/clearing, refinement <=2.5 cm/100 ms, limits.
#include <cmath>
#include <algorithm>
#include <cstdint>
struct V{double x=0,y=0,z=0;};
inline V operator+(V a,V b){return {a.x+b.x,a.y+b.y,a.z+b.z};}
inline V operator-(V a,V b){return {a.x-b.x,a.y-b.y,a.z-b.z};}
inline V operator*(V a,double s){return {a.x*s,a.y*s,a.z*s};}
inline double norm(V a){return std::sqrt(a.x*a.x+a.y*a.y+a.z*a.z);}
inline double dot(V a,V b){return a.x*b.x+a.y*b.y+a.z*b.z;}
inline bool finite(V a){return std::isfinite(a.x)&&std::isfinite(a.y)&&std::isfinite(a.z);}

struct Params{
 // Detection thresholds (identical to 0.9).
 double instantA=.075,instantH=.05,windowA=.09,windowH=.065,windowMs=120;
 double windowPathK=.05;      // extra coherent-window threshold per metre travelled inside the window
 // Consensus (pre-event anchors projected with integrated velocity).
 int estimator=3;             // 0: 0.9 coordinate median; 1: oldest consistent cluster; 2: Theil-Sen intercept;
                              // 3: change-point (0.9 median unless a precursor step is found inside the horizon)
 double horizonMs=200, baseHorizonMs=110, clusterTol=.008, spreadMax=.012, maxAdjust=.055, cpMin=.010;
 // Active episode tracking.
 bool gradualRecovery=true; double recMin=.015, recPathK=.10, recCos=.80, recCoh=.50, recWinMs=450, recDvK=.015; // recDvK: tolerated velocity lag (s) x velocity change in window
 bool partialRecovery=true; double recipTol=.045, releaseAbs=.010;
 bool stack=true; uint32_t maxStack=2; double stackMaxSpeed=1.5;
 bool creep=true; double creepMs=400, creepSpeed=.25, creepCos=.50, creepCoh=.35, creepMin=.010, creepMax=.05, creepRel=.5;
 double maxAccel=250;         // m/s^2: reported speed cannot collapse faster than this (velocity dropout)
 bool returnTest=true; double returnMs=4000, returnTol=.03, returnRel=.35, returnPathK=.05, returnDvK=.005, returnBefore=.6;
 bool continuation=true; double contMs=300, contGapMs=100, contMin=.004, contMax=.06, contCos=.80, contRel=1.0;
 // Tracking gaps (no pose callbacks) while a correction is active.
 bool gapTest=true; double gapMaxMs=600, gapTol0=.012, gapTolSpeed=.15;
 // Guards. Hard = 0.8 Recovery Guard (invalid, frame change, ADB clearing, long gap, ambiguous gap).
 double hardMs=1500, hardStableMs=500;
 bool softGuard=true; double softMs=600, softStableMs=300; bool softConsensus=true; // after a clean native recovery
 bool armGate=true; double armMs=1000, armStableMs=500;        // when AUTO is (re)enabled
};

struct Filter{
 Params P;
 V prev{},vel{},correction{},lastJump{},residual{};
 double last=0,peak=0,lastWindow=0,lastSpeed=0;
 uint64_t applied=0,blocked=0,gaps=0,recoveries=0;
 uint64_t released=0,absorbed=0,stacked=0,creeps=0,gapKept=0,gapReleased=0;
 uint32_t reason=0,guard=0,stackCount=0; // guard: 0 none, 1 hard, 2 soft, 3 arming
 bool have=false,recovering=false,active=false,started=false;
 double until=0,stableSince=0,episode=0;
 V firstJump{},refinement{},creepSum{},contSum{};double fitSpread=0,fitSpan=0,lastCont=0;uint32_t fitAnchors=0;
 uint64_t continued=0,returns=0,implausible=0;
 double vmax=0,vmaxT=0;
 V integrated{};
 struct Anchor{double t;V p,motion;}; Anchor anchors[64]{};unsigned ah=0,ac=0;
 struct Bucket{double t0=0;V r{},m{},v0{};}; Bucket bk[48]{};unsigned bh=0,bc=0; // 100 ms sums of residuals
 void clearBuckets(){bh=bc=0;}
 void account(double t,V r,V m){
  if(!bc||t-bk[(bh+47)%48].t0>=100){bk[bh]={t,{},{},velStart};bh=(bh+1)%48;bc=std::min(bc+1,48u);}
  auto& b=bk[(bh+47)%48];b.r=b.r+r;b.m=b.m+m;
 }
 // Unexplained displacement of the raw stream over the last returnMs (dead-reckoning residual) and its
 // uncertainty. Velocity scale error integrates to scale x net displacement (not path), lag to lag x dv.
 V drift(double t,double& unc)const{V d{},m{};V v0=vel;for(unsigned j=0;j<bc;j++){const auto& b=bk[(bh+47-j)%48];if(t-b.t0>P.returnMs)break;d=d+b.r;m=m+b.m;v0=b.v0;}
  unc=P.returnTol+P.returnPathK*norm(m)+P.returnDvK*norm(vel-v0);return d;}
 bool looksLikeReturn(V c,double t)const{
  if(!P.returnTest)return false;double unc;V d=drift(t,unc);double cn=norm(c);
  V before=d-c;double bn=norm(before);
  // full return: after the jump the stream agrees with dead reckoning again
  if(norm(d)<=std::max(unc,P.returnRel*cn)&&bn>=P.returnBefore*cn)return true;
  // partial return: the jump reduces a clearly established earlier displacement (anti-aligned, no overshoot)
  return bn>=std::max(.05,1.5*unc)&&dot(c,before)<=-.8*cn*bn&&cn<=bn+unc;
 }
 struct Slice{double start=0,end=0,n=0,path=0;V r{},v0{};double spd=0;}; Slice hist[64]{};unsigned head=0,count=0;

 void clearHistory(){head=count=0;}
 void clearAnchors(){ah=ac=0;integrated={};}
 void remember(V p,double t){anchors[ah]={t,p,integrated};ah=(ah+1)%64;ac=std::min(ac+1,64u);}
 void push(double t,double dt,double n,double path,V r){hist[head]={t-dt,t,n,path,r,velStart,std::max(norm(vel),norm(velStart))};head=(head+1)%64;count=std::min(count+1,64u);}
 V velStart{}; // velocity at the start of the current slice (set by step)
 void reset(){Params p=P;*this=Filter{};P=p;}
 void endEpisode(){active=false;correction={};firstJump={};refinement={};creepSum={};contSum={};episode=0;lastCont=0;stackCount=0;}
 // kind 1: hard guard (0.8 semantics). kind 2: soft guard after clean native recovery. kind 3: arming.
 void suspend(double t,uint32_t kind=1){
  if(!recovering)recoveries++;
  if(kind==2&&!P.softGuard)kind=1;   // without the soft guard a native recovery uses the 0.8 guard
  double ms=kind==2?P.softMs:kind==3?P.armMs:P.hardMs;
  if(!recovering||guard!=1||kind==1){guard=kind;until=t+ms;}
  else until=std::max(until,t+ms);
  recovering=true;stableSince=0;have=false;clearHistory();clearAnchors();clearBuckets();endEpisode();reason=6;
 }
 double stableNeed()const{return guard==2?P.softStableMs:guard==3?P.armStableMs:P.hardStableMs;}

 // Robust estimate of where the raw stream would be now without the event (pre-event anchors).
 bool consensus(V p,V candidate,double t,double dt,V& out){
  fitAnchors=0;fitSpread=0;fitSpan=0;
  V e[64];double age[64];unsigned k=0;
  for(unsigned j=0;j<ac;j++){ // newest -> oldest
   const auto& a=anchors[(ah+63-j)%64];double g=t-a.t;
   if(g>P.horizonMs)break;
   if(g<dt*.5)continue;
   V est=a.p+(integrated-a.motion);
   if(!finite(est))continue;
   e[k]=est;age[k]=g;k++;
  }
  unsigned kb=0;while(kb<k&&age[kb]<=P.baseHorizonMs)kb++;   // anchors inside the 0.9 horizon
  double xx[64],yy[64],zz[64];
  auto med=[](double* a,unsigned m){std::sort(a,a+m);return (a[(m-1)/2]+a[m/2])*.5;};
  auto median=[&](unsigned from,unsigned to){unsigned m=0;for(unsigned j=from;j<to;j++){xx[m]=e[j].x;yy[m]=e[j].y;zz[m]=e[j].z;m++;}return V{med(xx,m),med(yy,m),med(zz,m)};};
  auto spreadOf=[&](unsigned from,unsigned to,V c){double d[64];unsigned m=0;for(unsigned j=from;j<to;j++)d[m++]=norm(e[j]-c);return med(d,m);};
  bool ok=false;V base{};double spread=0;unsigned used=0;double span=0;
  if(kb>=4&&age[kb-1]>=40){base=median(0,kb);spread=spreadOf(0,kb,base);used=kb;span=age[kb-1];ok=true;}
  if(P.estimator==1&&k>=4&&age[k-1]>=40){
   // Oldest consistent cluster: grow from the 4 oldest anchors towards newer ones while they agree.
   unsigned from=k-4;V c=median(from,k);
   if(spreadOf(from,k,c)<=P.clusterTol){
    while(from>0&&norm(e[from-1]-c)<=P.clusterTol){from--;c=median(from,k);}
    base=c;spread=spreadOf(from,k,c);used=k-from;span=age[k-1];ok=true;
   }
  }else if(P.estimator==2&&ok){
   // Theil-Sen intercept at age 0 (removes a constant velocity bias). Per axis, 0.9 horizon.
   auto ts=[&](double V::*ax){double sl[64*63/2];unsigned m=0;
    for(unsigned i=0;i<kb;i++)for(unsigned j=i+1;j<kb;j++){double da=age[i]-age[j];if(std::fabs(da)>1e-6)sl[m++]=((e[i].*ax)-(e[j].*ax))/da;}
    double s=m?med(sl,m):0;double ic[64];for(unsigned i=0;i<kb;i++)ic[i]=(e[i].*ax)-s*age[i];return med(ic,kb);};
   base={ts(&V::x),ts(&V::y),ts(&V::z)};spread=spreadOf(0,kb,base);
  }else if(P.estimator==3){
   // Change-point: newest segment e[0..s) displaced by a step from the older segment. Baseline = the
   // youngest (<=6) anchors before the step, so velocity-integration error stays as small as in 0.9.
   double bestStep=0;unsigned bestS=0;V bestBase{};double bestSpread=0;
   for(unsigned sIdx=1;sIdx+4<=k;sIdx++){
    unsigned to=std::min(sIdx+6,k);
    V mo=median(sIdx,to);double so=spreadOf(sIdx,to,mo);if(so>P.clusterTol)continue;
    V mn=median(0,sIdx);double sn=spreadOf(0,sIdx,mn);if(sn>P.clusterTol*1.5)continue;
    double stepLen=norm(mn-mo);
    // A precursor is a discontinuity: most of the step must sit between two adjacent anchors.
    // A velocity-bias fan (projections drifting with age) is spread over many anchors and is rejected.
    if(norm(e[sIdx-1]-e[sIdx])<.6*stepLen)continue;
    if(stepLen>=P.cpMin&&stepLen>bestStep&&age[to-1]>=40){bestStep=stepLen;bestS=sIdx;bestBase=mo;bestSpread=so;}
   }
   if(bestS){base=bestBase;spread=bestSpread;used=std::min(bestS+6,k)-bestS;span=age[std::min(bestS+6,k)-1];ok=true;}
  }
  if(!ok)return false;
  V proposal=p-base;
  if(spread<=P.spreadMax&&norm(proposal-candidate)<=P.maxAdjust&&norm(proposal)>=.045&&norm(proposal)<=.45&&dot(proposal,candidate)>0){
   out=proposal;fitAnchors=used;fitSpread=spread;fitSpan=span;return true;
  }
  return false;
 }

 bool detect(V p,V r,double n,double dt,double t,double speed,double path,uint32_t mode,bool instantOnly){
  double instant=mode==2?P.instantH:P.instantA, window=mode==2?P.windowH:P.windowA;
  V candidate{};double span=0;
  if(n>=instant){candidate=r;span=dt;}
  else if(!instantOnly){
   push(t,dt,n,path,r);
   V sum{};double length=0,travel=0;
   for(unsigned j=0;j<count;j++){
    const auto& s=hist[(head+63-j)%64];
    double age=t-s.start;if(age>P.windowMs)break;
    sum=sum+s.r;length+=s.n;travel+=s.path;double sn=norm(sum);
    if(age>=24&&sn>=window+P.windowPathK*travel&&sn<=.45&&length>0&&sn/length>=.82){candidate=sum;span=age;break;}
   }
  }
  if(!span){remember(p,t);return false;}
  V refined;bool agreed=consensus(p,candidate,t,dt,refined);if(agreed)candidate=refined;
  if(instantOnly&&P.softConsensus&&!agreed){blocked++;reason=3;clearHistory();return false;} // soft guard: need anchors that agree
  // A jump that brings the raw stream back onto its own 4 s dead-reckoned trajectory is most likely
  // the native recovery of an earlier uncorrected displacement (missed onset, drift): never 'correct' it.
  if(looksLikeReturn(candidate,t)){blocked++;reason=15;returns++;clearHistory();clearAnchors();return false;}
  if(finite(candidate)&&norm(candidate)<=.45){
   correction=candidate*(-1);firstJump=candidate;refinement={};creepSum={};contSum={};episode=t;lastCont=t;stackCount=0;active=true;
   lastJump=candidate;lastWindow=span;applied++;reason=2;clearBuckets();
  }else{blocked++;reason=3;}
  clearHistory();clearAnchors();(void)speed;
  return active;
 }

 void activeStep(V p,V r,double n,double dt,double t,double speed,double path,uint32_t mode){
  double instant=mode==2?P.instantH:P.instantA;
  V b=correction*(-1);
  if(n>=instant){
   V nb=b+r;
   if(norm(nb)<=P.recipTol){released++;suspend(t,2);reason=7;return;}            // reciprocal native recovery
   if(P.partialRecovery&&dot(r,b)<0&&norm(nb)<norm(b)-.01){                       // partial native recovery
    correction=nb*(-1);absorbed++;reason=12;clearHistory();
    if(norm(nb)<P.releaseAbs){released++;suspend(t,2);reason=7;}
    return;
   }
   if(P.stack&&stackCount<P.maxStack&&speed<=P.stackMaxSpeed&&norm(nb)<=.45){      // second discontinuity
    V jump=r,refined;if(consensus(p,r,t,dt,refined))jump=refined;
    nb=b+jump;
    if(norm(nb)<=.45){correction=nb*(-1);stackCount++;stacked++;applied++;lastJump=jump;lastWindow=dt;reason=13;clearHistory();clearAnchors();return;}
   }
   blocked++;reason=9;clearHistory();return;
  }
  // 0.9 refinement: small aligned continuation in the first 100 ms (kept unchanged).
  if(t-episode<=100&&n>=.003&&n<=.035&&speed<.12&&dot(r,firstJump)>.8*n*norm(firstJump)){
   V nextRef=refinement+r;
   if(norm(nextRef)<=.025&&norm(correction-r)<=.45){correction=correction-r;refinement=nextRef;reason=8;clearHistory();remember(p,t);return;}
  }
  // Continuation of a jump that is still in progress (multi-pose onset): per-pose residuals aligned with
  // the detected jump, shortly after detection and without pauses. Bounded by the jump itself.
  if(P.continuation&&t-episode<=P.contMs&&t-lastCont<=P.contGapMs&&n>=P.contMin&&n<=P.contMax&&dot(r,firstJump)>=P.contCos*n*norm(firstJump)){
   V next=contSum+r;
   if(norm(next)<=P.contRel*norm(firstJump)&&norm(b+r)<=.45){correction=correction-r;contSum=next;lastCont=t;continued++;reason=14;clearHistory();remember(p,t);return;}
  }
  // Coherent window while active: gradual native recovery (towards zero) or bounded creep.
  // All windows up to the horizon are evaluated and the one explaining the most motion wins, so a
  // recovery is absorbed in one decision instead of a first short slice.
  push(t,dt,n,path,r);
  V S{};double len=0,travel=0;double wmax=std::max(P.recWinMs,P.creep?P.creepMs:0.);
  V bestRec{},bestCreep{};double bestRecGain=0,bestCreepLen=0;
  double bn=norm(b),wspd=0;
  for(unsigned j=0;j<count;j++){
   const auto& s=hist[(head+63-j)%64];
   double age=t-s.start;if(age>wmax)break;
   S=S+s.r;len+=s.n;travel+=s.path;wspd=std::max(wspd,s.spd);double sn=norm(S);
   if(age<24||len<=0||sn<=0)continue;
   double coh=sn/len;double lagTol=P.recDvK*norm(vel-s.v0);   // residual a lagging velocity would create
   if(P.gradualRecovery&&age<=P.recWinMs&&coh>=P.recCoh&&sn>=std::min(P.recMin,.6*bn)+P.recPathK*travel+lagTol&&dot(S,b)<-P.recCos*sn*bn){
    double gain=-dot(S,b)/bn;if(gain>bestRecGain){bestRecGain=gain;bestRec=S;}
   }
   if(P.creep&&t-episode<=P.creepMs&&wspd<P.creepSpeed&&coh>=P.creepCoh&&sn>=P.creepMin+P.recPathK*travel+lagTol&&dot(S,firstJump)>=P.creepCos*sn*norm(firstJump)){
    double cap=std::min(P.creepMax,P.creepRel*norm(firstJump));
    if(norm(creepSum+refinement+S)<=cap&&norm(b+S)<=.45&&sn>bestCreepLen){bestCreepLen=sn;bestCreep=S;}
   }
  }
  if(bestRecGain>0){
   V nb=b+bestRec;
   if(norm(nb)<P.releaseAbs||dot(nb,b)<=0){released++;suspend(t,2);reason=7;return;}
   correction=nb*(-1);absorbed++;reason=12;clearHistory();remember(p,t);return;
  }
  if(bestCreepLen>0){correction=correction-bestCreep;creepSum=creepSum+bestCreep;creeps++;reason=8;clearHistory();remember(p,t);return;}
  remember(p,t);
 }

 void step(V p,V v,double t,uint32_t mode){
  if(!mode){reset();return;}
  if(!finite(p)||!finite(v)||!std::isfinite(t)){suspend(t,1);return;}
  if(!started){started=true;if(P.armGate){suspend(t,3);recoveries=0;}}
  double dt=t-last;
  if(!have){prev=p;vel=v;last=t;have=true;if(!recovering)remember(p,t);return;}
  if(dt<=0)return;
  V motion=(v+vel)*(dt*.0005);
  V r=p-prev-motion;
  double speed=std::max(norm(v),norm(vel));
  if(dt>60){
   gaps++;
   bool handled=false;
   if(active&&P.gapTest&&dt<=P.gapMaxMs&&speed<=2.0){
    // Two hypotheses across the gap: bias unchanged (keep) or native recovery during the gap (release).
    // Dead-reckoning uncertainty across the gap grows with the velocity change (curved path) and speed.
    double tol=P.gapTol0+P.gapTolSpeed*speed*dt*.001+.5*norm(v-vel)*dt*.001;
    double keep=norm(r),rel=norm(r-correction);
    bool decisive=tol<=.3*norm(correction);
    if(decisive&&keep<=tol&&keep<rel*.35){gapKept++;reason=10;handled=true;clearHistory();clearAnchors();}
    else if(decisive&&rel<=tol&&rel<keep*.35){gapReleased++;released++;suspend(t,2);reason=11;handled=true;}
    // ambiguous: fall through to the 0.9 rule (keep up to 250 ms, 0.8 guard beyond)
   }
   if(!handled){
    if(dt>250){suspend(t,1);}
    else{clearHistory();clearAnchors();stableSince=0;reason=4;}
   }
   prev=p;vel=v;last=t;have=true;if(!recovering||guard==2)remember(p,t);return;
  }
  double path=norm(motion);
  integrated=integrated+motion;
  double n=norm(r);
  velStart=vel;
  if(!active&&(!recovering||guard>=2))account(t,r,motion);   // not across hard guards (stream discontinuous)
  prev=p;vel=v;last=t;residual=r;lastSpeed=speed;peak=std::max(peak,n);
  if(recovering){
   bool unstable=guard==3?n>.03:(n>.012||speed>1.5);   // arming: no discontinuity; guards: 0.8 rule
   if(unstable)stableSince=0;
   else if(!stableSince)stableSince=t;
   reason=6;
   if(guard==2&&P.softGuard){
    // After a clean native recovery the stream is native again: keep anchors and allow only clean
    // single-pose onsets (no windowed detection) so a second fault is not left uncorrected for 2 s.
    double instant=mode==2?P.instantH:P.instantA;
    if(n>=instant&&speed<=2.0&&n<=.45){
     if(detect(p,r,n,dt,t,speed,path,mode,true)){recovering=false;guard=0;return;}
    }else remember(p,t);
   }
   if(t>=until&&stableSince&&t-stableSince>=stableNeed()){
    bool keep=guard==2&&P.softGuard;recovering=false;guard=0;clearHistory();if(!keep)clearAnchors();remember(p,t);reason=7;
   }
   return;
  }
  // Velocity plausibility: a reported speed far below what the hand had a few ms ago means a velocity
  // dropout, not a stop. The residual is then meaningless: treat like the fast gate.
  double plausible=vmax-P.maxAccel*(t-vmaxT)*.001;
  if(speed>=plausible){vmax=speed;vmaxT=t;}
  bool dropout=P.maxAccel>0&&speed<.3&&plausible>1.0;   // signature: reported velocity ~0 right after a fast swing
  if(dropout)implausible++;
  if(speed>2.0||n>.45||dropout){
   if(n>=(mode==2?P.instantH:P.instantA)){blocked++;reason=1;}
   // While a correction is active keep accumulating the window (no decision now): a native recovery
   // that happens during a fast swing is then recognised as soon as the hand slows down.
   if(active&&n<=.45){push(t,dt,n,path,r);clearAnchors();return;}
   clearHistory();clearAnchors();return;
  }
  if(active){activeStep(p,r,n,dt,t,speed,path,mode);return;}
  detect(p,r,n,dt,t,speed,path,mode,false);
 }
};

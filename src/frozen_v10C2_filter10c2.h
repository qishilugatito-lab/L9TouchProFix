#pragma once
// L9 Touch Pro Fix 1.0C.2 (Claude candidate) - per-hand positional fault estimator.
// 1.0C.2 = frozen 1.0C.1 + static-context discontinuity test (real captures two historical sessions): a 3-7.5 cm
// single-callback displacement with the hand demonstrably still (reported speeds, quiet residual history,
// kinematic bound for the callback interval, adaptive static noise scale, no frozen-pose signature) is a tracking
// discontinuity: onset, recurrence after a partial recovery (stack), partial recovery (absorb) or release, in the
// same callback. Everything else is unchanged from 1.0C.1 (asV10C1() restores 1.0C.1 exactly).
// 1.0C.1 = frozen 1.0C + callback-time robustness (duplicates/bursts/out-of-order), per-step event bits for the
// driver event log, cheaper window scans, and the review-010 adversarial fixes (see REPORT). Time base: callback arrival.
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
 bool gradualRecovery=true; double recMin=.015, recPathK=.10, recCos=.80, recCoh=.50, recWinMs=900, recDvK=.015; // recDvK: tolerated velocity lag (s) x velocity change in window
 bool partialRecovery=true; double recipTol=.045, releaseAbs=.010;
 double releaseRel=.15, releaseRelMax=.03, freshBelow=.035; // 1.0C.1: leftovers after absorbing a recovery; tiny active offsets do not take the stacking path
 bool stack=true; uint32_t maxStack=2; double stackMaxSpeed=1.5;
 bool creep=true; double creepMs=400, creepSpeed=.25, creepCos=.50, creepCoh=.35, creepMin=.010, creepMax=.05, creepRel=.5;
 // 1.0C.1 confirmation of gradual recovery/creep: the displacement must happen with no reported velocity for
 // >= staticMs (a lagging reach shows its velocity within that time), or the residual stream must have gone
 // quiet after motion (lag transients cancel, a bias change stays).
 uint32_t confirmRec=2; double staticSpeed=.15, staticMs=120, quietMs=100, quietFrac=.35, quietDv=.2; // 1: static/quiet; 2: delayed by velocity latency
 double confirmBaseMs=0, confirmLagK=2, confirmMaxMs=150, confirmRev=.3, lagUnknown=0; // latency assumed until the lag estimate is excited
 bool velHold=true; uint32_t velHoldMax=2; double velHoldZero=.05; // reported speed collapsing to ~0 in one pose = dropout: hold last velocity (max 2 poses)
 bool lagComp=true; double lagMax=.08,lagMin=-.01,lagForgetMs=20000,lagMinExcite=.5; // online velocity-lag estimate (s)
 double minDtMs=1.5;          // callbacks closer than this (bursts/duplicates) are not used for estimation
 // 1.0C.2 static-context discontinuity test (GLR-style: threshold = max(floor, k*adaptive static noise, kinematic bound)).
 bool lowSpeed=true;           // master switch (false = 1.0C.1)
 bool recur=true;              // allow the test while a correction is active (recurrence / partial recovery / release)
 double lsMin=.04, lsMinAligned=.03, lsCos=.70;   // floor; floor when aligned (|cos|) with the active offset
 double lsSpeed=.10, lsPreSpeed=.15, lsPreMs=500, lsQuiet=.006; // still hand: now, and over the previous 500 ms
                                // (dev seed 1000: 200 ms let fast starts after short rests and jittering frozen poses through)
 double lsAccel=150, lsK=2.0, lsMaxDt=20;         // kinematic bound: lsK*(v*dt + a*dt^2/2); longer callback gaps are not judged
 double lsNoiseK=15, lsNoiseTau=10000, lsNoise0=.0005; // adaptive static innovation scale (EWMA of |r|)
 uint32_t lsFreeze=8; double lsFreezeEps=1e-6;    // >=8 consecutive identical positions, exactly-zero velocities or identical
                                                   // non-zero velocities = frozen pose: its resume jump is not evidence
 double lagSegMs=8;            // 1.0C.2: velocity-lag regression on >=8 ms segments (sum r0 ~ L * sum dv); 0 = 1.0C.1 per-callback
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

enum Ev:uint32_t{EV_DETECT=1,EV_STACK=2,EV_ABSORB=4,EV_RELEASE=8,EV_CONT=16,EV_CREEP=32,EV_REFINE=64,EV_BLOCK=128,EV_RETURN=256,
 EV_GUARD=512,EV_GAPKEEP=1024,EV_GAPREL=2048,EV_DROPOUT=4096,EV_REARM=8192,EV_TIME=16384,EV_LOWSPEED=32768};
struct Filter{
 Params P;
 uint32_t ev=0;            // events of the last call (cleared by the caller before step/suspend)
 uint64_t duplicates=0,bursts=0,outOfOrder=0;
 double lagNum=0,lagDen=0,lagHat=0;uint32_t holdCount=0;uint64_t velHolds=0;   // r0 ~ lag * dv regression with forgetting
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
 // 1.0C.2 static-context state
 struct Recent{double t=0,spd=0,n=0;V r{};}; Recent rc[256]{};unsigned rh=0,rcn=0;
 double sNoise=-1,frozenT=-1e18;uint32_t freezeRun=0,velFreezeRun=0;bool lsJ=false;uint64_t lowSpeedEvents=0;
 V leftover{};double leftoverT=-1e18;   // bias estimate still present when an episode was released (its later native return is not a fault)
 V segR0{},segDv{};double segDt=0,segN=0,segSpd=0;
 void segClear(){segR0={};segDv={};segDt=segN=segSpd=0;}
 void lsClear(){rh=rcn=0;freezeRun=0;velFreezeRun=0;segClear();}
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
  recovering=true;stableSince=0;have=false;clearHistory();clearAnchors();clearBuckets();endEpisode();reason=6;ev|=EV_GUARD;if(kind!=2)lsClear();
 }
 double stableNeed()const{return guard==2?P.softStableMs:guard==3?P.armStableMs:P.hardStableMs;}

 // Robust estimate of where the raw stream would be now without the event (pre-event anchors).
 bool consensus(V p,V candidate,double t,double dt,V& out){
  double minN=lsJ?.02:.045;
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
  if(spread<=P.spreadMax&&norm(proposal-candidate)<=P.maxAdjust&&norm(proposal)>=minN&&norm(proposal)<=.45&&dot(proposal,candidate)>0){
   out=proposal;fitAnchors=used;fitSpread=spread;fitSpan=span;return true;
  }
  return false;
 }

 bool detect(V p,V r,double n,double dt,double t,double speed,double path,uint32_t mode,bool instantOnly){
  double instant=mode==2?P.instantH:P.instantA, window=mode==2?P.windowH:P.windowA;
  V candidate{};double span=0;
  if(n>=instant||lsJ){candidate=r;span=dt;}
  else if(!instantOnly){
   push(t,dt,n,path,r);
   V sum{};double length=0,travel=0;
   for(unsigned j=0;j<count;j++){
    const auto& s=hist[(head+63-j)%64];
    double age=t-s.start;if(age>P.windowMs)break;
    sum=sum+s.r;length+=s.n;travel+=s.path;if(length<window)continue;double sn=norm(sum);
    if(age>=24&&sn>=window+P.windowPathK*travel&&sn<=.45&&length>0&&sn/length>=.82){candidate=sum;span=age;break;}
   }
  }
  if(!span){remember(p,t);return false;}
  if(lsJ&&n<instant&&t-leftoverT<=20000&&norm(r+leftover)<=std::max(.012,.35*norm(leftover))){   // native return of a released leftover
   blocked++;reason=15;returns++;ev|=EV_RETURN;leftover={};leftoverT=-1e18;clearHistory();clearAnchors();return false;}
  V refined;bool agreed=consensus(p,candidate,t,dt,refined);if(agreed)candidate=refined;
  if(instantOnly&&P.softConsensus&&!agreed){blocked++;reason=3;ev|=EV_BLOCK;clearHistory();return false;} // soft guard: need anchors that agree
  // A jump that brings the raw stream back onto its own 4 s dead-reckoned trajectory is most likely
  // the native recovery of an earlier uncorrected displacement (missed onset, drift): never 'correct' it.
  if(looksLikeReturn(candidate,t)){blocked++;reason=15;returns++;ev|=EV_RETURN;clearHistory();clearAnchors();return false;}
  if(finite(candidate)&&norm(candidate)<=.45){
   correction=candidate*(-1);firstJump=candidate;refinement={};creepSum={};contSum={};episode=t;lastCont=t;stackCount=0;active=true;
   lastJump=candidate;lastWindow=span;applied++;reason=2;clearBuckets();ev|=EV_DETECT;if(lsJ&&n<instant){ev|=EV_LOWSPEED;lowSpeedEvents++;reason=16;}
  }else{blocked++;reason=3;ev|=EV_BLOCK;}
  clearHistory();clearAnchors();(void)speed;
  return active;
 }

 void activeStep(V p,V r,double n,double dt,double t,double speed,double path,uint32_t mode){
  double instant=mode==2?P.instantH:P.instantA;
  V b=correction*(-1);
  if(n>=instant||lsJ){
   if(lsJ&&n<instant){
    ev|=EV_LOWSPEED;lowSpeedEvents++;
    // a sub-threshold displacement that brings the stream back near its pre-episode position is a release
    // (transient spike reverting, small native recovery), never a fresh onset of the reverse jump
    double tol=std::max(P.releaseAbs,std::min(P.recipTol,.35*norm(b)));
    if(norm(b+r)<=tol){released++;V lo=b+r;suspend(t,2);leftover=lo;leftoverT=t;reason=7;ev|=EV_RELEASE;return;}
   }
   bool sub=lsJ&&n<instant;   // sub-threshold: the absolute 4.5 cm reciprocal tolerance of 0.9 is not used (too lax for 3-7 cm events)
   if(P.freshBelow>0&&norm(b)<P.freshBelow){   // leftover of a recovered episode: a new jump is a fresh onset, not a stack
    released++;ev|=EV_RELEASE;if(P.lowSpeed){leftover=b;leftoverT=t;}endEpisode();clearHistory();
    detect(p,r,n,dt,t,speed,path,mode,true);return;
   }
   V nb=b+r;
   if(!sub&&norm(nb)<=P.recipTol){released++;suspend(t,2);if(P.lowSpeed){leftover=nb;leftoverT=t;}reason=7;ev|=EV_RELEASE;return;}            // reciprocal native recovery
   if(P.partialRecovery&&dot(r,b)<0&&norm(nb)<norm(b)-.01){                       // partial native recovery
    correction=nb*(-1);absorbed++;reason=12;ev|=EV_ABSORB;clearHistory();
    if(norm(nb)<P.releaseAbs){released++;suspend(t,2);if(P.lowSpeed){leftover=nb;leftoverT=t;}reason=7;ev|=EV_RELEASE;}
    return;
   }
   if(P.stack&&stackCount<P.maxStack&&speed<=P.stackMaxSpeed&&norm(nb)<=.45){      // second discontinuity
    V jump=r,refined;if(consensus(p,r,t,dt,refined))jump=refined;
    nb=b+jump;
    if(norm(nb)<=.45){correction=nb*(-1);stackCount++;stacked++;applied++;lastJump=jump;lastWindow=dt;reason=13;ev|=EV_STACK;clearHistory();clearAnchors();return;}
   }
   blocked++;reason=9;ev|=EV_BLOCK;clearHistory();return;
  }
  // 0.9 refinement: small aligned continuation in the first 100 ms (kept unchanged).
  if(t-episode<=100&&n>=.003&&n<=.035&&speed<.12&&dot(r,firstJump)>.8*n*norm(firstJump)){
   V nextRef=refinement+r;
   if(norm(nextRef)<=.025&&norm(correction-r)<=.45){correction=correction-r;refinement=nextRef;reason=8;ev|=EV_REFINE;clearHistory();remember(p,t);return;}
  }
  // Continuation of a jump that is still in progress (multi-pose onset): per-pose residuals aligned with
  // the detected jump, shortly after detection and without pauses. Bounded by the jump itself.
  if(P.continuation&&t-episode<=P.contMs&&t-lastCont<=P.contGapMs&&n>=P.contMin&&n<=P.contMax&&dot(r,firstJump)>=P.contCos*n*norm(firstJump)){
   V next=contSum+r;
   if(norm(next)<=P.contRel*norm(firstJump)&&norm(b+r)<=.45){correction=correction-r;contSum=next;lastCont=t;continued++;reason=14;ev|=EV_CONT;clearHistory();remember(p,t);return;}
  }
  // Coherent window while active: gradual native recovery (towards zero) or bounded creep.
  // All windows up to the horizon are evaluated and the one explaining the most motion wins, so a
  // recovery is absorbed in one decision instead of a first short slice.
  push(t,dt,n,path,r);
  V S{};double len=0,travel=0;double wmax=std::max(P.recWinMs,P.creep?P.creepMs:0.);
  V bestRec{},bestCreep{};double bestRecGain=0,bestCreepLen=0;
  double bn=norm(b),wspd=0;double minNeed=std::min(std::min(P.recMin,.6*bn),P.creepMin);
  double qlen=0;V qv0=vel;bool qFull=false;
  for(unsigned j=0;j<count;j++){const auto& s=hist[(head+63-j)%64];if(t-s.start>P.quietMs){qFull=true;break;}qlen+=s.n;qv0=s.v0;}
  bool quiet=qFull&&norm(vel-qv0)<=P.quietDv;
  // Mode 2: decide on windows that ended at least Tc ago (Tc grows with the estimated velocity latency), and
  // only if the most recent Tc does not reverse them: a lagging reach cancels within its latency, a bias change does not.
  double Lc=(P.lagComp&&lagDen>=P.lagMinExcite)?std::max(0.,lagHat):P.lagUnknown;
  double Tc=P.confirmRec==2?std::min(P.confirmMaxMs,P.confirmLagK*Lc*1000+P.confirmBaseMs):0;
  V Sr{};unsigned jr=0;
  if(Tc>0)for(;jr<count;jr++){const auto& s=hist[(head+63-jr)%64];if(t-s.end>=Tc)break;Sr=Sr+s.r;}
  for(unsigned j=0;j<count;j++){
   const auto& s=hist[(head+63-j)%64];
   double age=t-s.start;if(age>wmax)break;
   S=S+s.r;len+=s.n;travel+=s.path;wspd=std::max(wspd,s.spd);double sn=norm(S);
   if(age<24||len<=0||sn<=0||len<minNeed)continue;              // |S|<=sum|r|: no threshold can pass yet
   double coh=sn/len;double lagTol=P.recDvK*norm(vel-s.v0);   // residual a lagging velocity would create
   bool confirmed=true;
   if(P.confirmRec==1)confirmed=(wspd<P.staticSpeed&&age>=P.staticMs)||(quiet&&qlen<=P.quietFrac*sn&&age>P.quietMs);
   if(P.confirmRec==2){
    if(j<jr||age<Tc+24){confirmed=false;}
    else{V So=S-Sr;double so=norm(So);confirmed=so>0&&dot(Sr,So)>=-P.confirmRev*so*so;}
   }
   if(P.gradualRecovery&&confirmed&&age<=P.recWinMs&&coh>=P.recCoh&&sn>=std::min(P.recMin,.6*bn)+P.recPathK*travel+lagTol&&dot(S,b)<-P.recCos*sn*bn){
    double gain=-dot(S,b)/bn;if(gain>bestRecGain){bestRecGain=gain;bestRec=S;}
   }
   if(P.creep&&t-episode<=P.creepMs&&wspd<(P.confirmRec==1?P.staticSpeed:P.creepSpeed)&&(P.confirmRec!=1||age>=100)&&confirmed&&coh>=P.creepCoh&&sn>=P.creepMin+P.recPathK*travel+lagTol&&dot(S,firstJump)>=P.creepCos*sn*norm(firstJump)){
    double cap=std::min(P.creepMax,P.creepRel*norm(firstJump));
    if(norm(creepSum+refinement+S)<=cap&&norm(b+S)<=.45&&sn>bestCreepLen){bestCreepLen=sn;bestCreep=S;}
   }
  }
  if(bestRecGain>0){
   V nb=b+bestRec;
   double relTol=std::max(P.releaseAbs,std::min(P.releaseRelMax,P.releaseRel*norm(firstJump)));
   if(norm(nb)<relTol||dot(nb,b)<=0){released++;suspend(t,2);if(P.lowSpeed){leftover=nb;leftoverT=t;}reason=7;ev|=EV_RELEASE;return;}
   correction=nb*(-1);absorbed++;reason=12;ev|=EV_ABSORB;clearHistory();remember(p,t);return;
  }
  if(bestCreepLen>0){correction=correction-bestCreep;creepSum=creepSum+bestCreep;creeps++;reason=8;ev|=EV_CREEP;clearHistory();remember(p,t);return;}
  remember(p,t);
 }

 void step(V p,V v,double t,uint32_t mode){
  if(!mode){reset();return;}
  if(!finite(p)||!finite(v)||!std::isfinite(t)){suspend(t,1);return;}
  if(!started){started=true;if(P.armGate){suspend(t,3);recoveries=0;}}
  double dt=t-last;
  if(!have){prev=p;vel=v;last=t;have=true;if(!recovering)remember(p,t);return;}
  // Callback time hygiene: out-of-order and duplicate/burst callbacks never become the baseline, so the next
  // residual is computed over a consistent interval (no artificial jump, no artificial gap).
  if(dt<0){outOfOrder++;ev|=EV_TIME;return;}
  if(dt<=0||dt<P.minDtMs){if(norm(p-prev)<1e-7)duplicates++;else bursts++;ev|=EV_TIME;return;}
  if(norm(p-prev)<P.lsFreezeEps){freezeRun++;if(freezeRun>=P.lsFreeze)frozenT=t;}else{if(freezeRun>=P.lsFreeze)frozenT=t;freezeRun=0;}
  if(norm(v)<1e-7||(norm(v)>.02&&norm(v-vel)<1e-9)){velFreezeRun++;if(velFreezeRun>=P.lsFreeze)frozenT=t;}else{if(velFreezeRun>=P.lsFreeze)frozenT=t;velFreezeRun=0;}
  // Motion model: trapezoid of reported velocity + estimated reporting lag x velocity change. A reported
  // velocity delayed or low-passed by L makes the raw innovation r0 ~ L*(v_k - v_k-1); L is estimated online
  // from normal tracking only (small residuals, real velocity change) and removed, so real reaches/impacts
  // with lagging velocity do not look like position faults or native recoveries.
  if(P.velHold){
   // hold only when the position confirms the hand kept moving (a real stop moves less than half the step)
   if(norm(vel)>.5&&norm(v)<P.velHoldZero&&holdCount<P.velHoldMax&&norm(p-prev-vel*(dt*.001))<norm(p-prev-(v+vel)*(dt*.0005))){v=vel;holdCount++;velHolds++;implausible++;ev|=EV_DROPOUT;}
   else holdCount=0;
  }
  V dv=v-vel;
  V motion0=(v+vel)*(dt*.0005);
  V r0=p-prev-motion0;
  double Lh=P.lagComp?lagHat:0;
  V motion=motion0+dv*Lh;
  V r=p-prev-motion;
  double speed=std::max(norm(v),norm(vel));
  if(P.lagComp&&P.lagSegMs>0){
   // high callback rates (real Quest Pro: ~288/s, median 3.4 ms): per-callback velocity changes are too small to
   // excite the regression, so it runs on segments of >= lagSegMs (the model telescopes: sum r0 ~ L * sum dv).
   if(dt>60||recovering)segClear();
   else{segR0=segR0+r0;segDv=segDv+dv;segDt+=dt;segN=std::max(segN,norm(r));segSpd=std::max(segSpd,speed);
    if(segDt>=P.lagSegMs){
     double dd=dot(segDv,segDv);
     if(segDt<=40&&dd>.0025&&segN<.02&&norm(segR0)<.03&&segSpd<=2.0){
      double f=std::exp(-segDt/P.lagForgetMs);lagNum=lagNum*f+dot(segR0,segDv);lagDen=lagDen*f+dd;
      if(lagDen>=P.lagMinExcite)lagHat=std::min(P.lagMax,std::max(P.lagMin,lagNum/lagDen));
     }
     segClear();
    }
   }
  }else if(P.lagComp&&dt>=5&&dt<=40){
   double dd=dot(dv,dv);
   if(dd>.0025&&norm(r)<.02&&norm(r0)<.03&&speed<=2.0&&!recovering){
    double f=std::exp(-dt/P.lagForgetMs);lagNum=lagNum*f+dot(r0,dv);lagDen=lagDen*f+dd;
    if(lagDen>=P.lagMinExcite)lagHat=std::min(P.lagMax,std::max(P.lagMin,lagNum/lagDen));
   }
  }
  if(dt>60){
   gaps++;
   bool handled=false;
   if(active&&P.gapTest&&dt<=P.gapMaxMs&&speed<=2.0){
    // Two hypotheses across the gap: bias unchanged (keep) or native recovery during the gap (release).
    // Dead-reckoning uncertainty across the gap grows with the velocity change (curved path) and speed.
    double tol=P.gapTol0+P.gapTolSpeed*speed*dt*.001+.5*norm(v-vel)*dt*.001;
    double keep=norm(r),rel=norm(r-correction);
    bool decisive=tol<=.3*norm(correction);
    if(decisive&&keep<=tol&&keep<rel*.35){gapKept++;reason=10;ev|=EV_GAPKEEP;handled=true;clearHistory();clearAnchors();}
    else if(decisive&&rel<=tol&&rel<keep*.35){V lo=r-correction;gapReleased++;released++;suspend(t,2);if(P.lowSpeed){leftover=lo;leftoverT=t;}reason=11;ev|=EV_GAPREL|EV_RELEASE;handled=true;}
    // ambiguous: fall through to the 0.9 rule (keep up to 250 ms, 0.8 guard beyond)
   }
   lsClear();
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
  lsJ=lsTest(t,dt,speed,n,r,mode);
  uint32_t ev0=ev;
  stepTail(p,r,n,dt,t,speed,path,mode);
  // static-context history; callbacks taken as a discontinuity are 'explained' (n=0) so a revert can be judged
  bool explained=((ev&~ev0)&(EV_DETECT|EV_STACK|EV_ABSORB|EV_RELEASE|EV_GAPREL))!=0;
  rc[rh]={t,speed,explained?0.:n,explained?V{}:r};rh=(rh+1)%256;rcn=std::min(rcn+1,256u);
  if(!explained&&lsCtx&&n<.5*lsThr){double f=std::exp(-dt/P.lsNoiseTau);sNoise=sNoise<0?n:sNoise*f+n*(1-f);}
  lsJ=false;
 }
 // 1.0C.2 static-context discontinuity test. True: this single-callback displacement (below the 0.9 instant
 // threshold) is treated like an instant jump by detect()/activeStep() in this same callback.
 double lsThr=0;bool lsCtx=false;
 bool lsTest(double t,double dt,double speed,double n,V r,uint32_t mode){
  lsCtx=false;lsThr=0;
  if(!P.lowSpeed||(active&&!P.recur))return false;
  if(recovering&&guard!=2)return false;          // hard guard / arming: stream not trusted yet
  if(dt>P.lsMaxDt||speed>P.lsSpeed)return false;
  if(freezeRun>=P.lsFreeze||velFreezeRun>=P.lsFreeze||t-frozenT<=P.lsPreMs)return false;
  double span=0,maxSp=0,maxN=0;V sum{};unsigned k=0;
  for(unsigned j=0;j<rcn;j++){const auto& e=rc[(rh+255-j)%256];double age=t-e.t;if(age>P.lsPreMs)break;span=age;maxSp=std::max(maxSp,e.spd);maxN=std::max(maxN,e.n);sum=sum+e.r;k++;}
  if(k<4||span<.75*P.lsPreMs||maxSp>P.lsPreSpeed||maxN>P.lsQuiet||norm(sum)>P.lsQuiet)return false;
  lsCtx=true;
  double sn=sNoise<0?P.lsNoise0:sNoise;double base=P.lsMin;
  if(active){V b=correction*(-1);double bn=norm(b);if(bn>0&&n>0&&std::fabs(dot(r,b))>=P.lsCos*n*bn)base=P.lsMinAligned;}
  double vs=std::max(maxSp,speed),dts=dt*.001;
  lsThr=std::max(std::max(base,P.lsNoiseK*sn),P.lsK*(vs*dts+.5*P.lsAccel*dts*dts));
  double instant=mode==2?P.instantH:P.instantA;
  return n>=lsThr&&n<instant&&n<=.45;
 }
 void stepTail(V p,V r,double n,double dt,double t,double speed,double path,uint32_t mode){
  if(recovering){
   bool unstable=guard==3?n>.03:(n>.012||speed>1.5);   // arming: no discontinuity; guards: 0.8 rule
   if(unstable)stableSince=0;
   else if(!stableSince)stableSince=t;
   reason=6;
   if(guard==2&&P.softGuard){
    // After a clean native recovery the stream is native again: keep anchors and allow only clean
    // single-pose onsets (no windowed detection) so a second fault is not left uncorrected for 2 s.
    double instant=mode==2?P.instantH:P.instantA;
    if((n>=instant||lsJ)&&speed<=2.0&&n<=.45){
     if(detect(p,r,n,dt,t,speed,path,mode,true)){recovering=false;guard=0;return;}
    }else remember(p,t);
   }
   if(t>=until&&stableSince&&t-stableSince>=stableNeed()){
    bool keep=guard==2&&P.softGuard;recovering=false;guard=0;clearHistory();if(!keep)clearAnchors();remember(p,t);reason=7;ev|=EV_REARM;
   }
   return;
  }
  // Velocity plausibility: a reported speed far below what the hand had a few ms ago means a velocity
  // dropout, not a stop. The residual is then meaningless: treat like the fast gate.
  double plausible=vmax-P.maxAccel*(t-vmaxT)*.001;
  if(speed>=plausible){vmax=speed;vmaxT=t;}
  bool dropout=P.maxAccel>0&&speed<.3&&plausible>1.0;   // signature: reported velocity ~0 right after a fast swing
  if(dropout){implausible++;ev|=EV_DROPOUT;}
  if(speed>2.0||n>.45||dropout){
   if(n>=(mode==2?P.instantH:P.instantA)){blocked++;reason=1;ev|=EV_BLOCK;}
   // While a correction is active keep accumulating the window (no decision now): a native recovery
   // that happens during a fast swing is then recognised as soon as the hand slows down.
   if(active&&n<=.45){push(t,dt,n,path,r);clearAnchors();return;}
   clearHistory();clearAnchors();return;
  }
  if(active){activeStep(p,r,n,dt,t,speed,path,mode);return;}
  detect(p,r,n,dt,t,speed,path,mode,false);
 }
};
// 1.0C.2 additions off: identical decisions to 1.0C.1.
inline void asV10C1(Params& z){z.lowSpeed=false;z.lagSegMs=0;}
// Every 1.0C.1 addition off (with the 1.0C ones switched off by the caller): reproduces 0.9 exactly.
inline void compatOff(Params& z){z.minDtMs=0;z.lagComp=false;z.velHold=false;z.confirmRec=0;z.recWinMs=0;z.releaseRel=0;z.freshBelow=0;}

#pragma once
// L9 Touch Pro Fix 1.0C.5 (Claude candidate) - per-hand positional fault estimator.
// 1.0C.5 (review 021, real session a historical session) = 1.0C.4 plus the controller's own orientation as corroborating evidence:
//  - angular innovation: residual rotation between the reported orientation and the one predicted from the reported angular
//    velocity (body frame, rad/s; checked on the real capture), accumulated between orientation updates (the real stream
//    updates the quaternion in bursts), with a latency allowance. Its noise grows with |w| (real session: p99.9 0.30 deg
//    below 0.5 rad/s, ~1 deg at 0.75, 2-6 deg above 2 rad/s), so it is scaled by an envelope a + b|w| times an adaptive
//    factor (online p99 of the normalised innovation). Strong = >= angZ envelopes. Real session: all 3 onsets (4.8/19.1/
//    9.3 deg) and 2 of 3 later orientation returns are strong; no other callback is (max 1.0 envelope).
//  - NOT a physical reference and never applied to the rotation: orientation comes from the same tracker. It only weighs
//    hypotheses: (1) an ambiguous step that coincides with a strong rotation jump is a tracking event (prior angPStrong);
//    (2) every hypothesis carries the rotation jumps attributed to tracking (ro); a strong rotation jump not taken by any
//    rule is a tracking event in orientation for every hypothesis (rotation-only relocalisation); (3) a step that would
//    bring a hypothesis back to the native baseline while its orientation state stays strongly offset is not a full-pose
//    return (real session: orientation returned to its pre-fault value, as the inverse jump, before the position each
//    time) and that hypothesis loses weight (angInconsW). Missing or invalid orientation (norm, non-finite, exactly-zero
//    angular velocity for > angWHoldMs, stale quaternion > angMaxStaleMs) = no cue: 1.0C.4 behaviour.
//  - step uncertainty from the velocity model: the sigma added by a judged step grows with lrMax x |dv| (velocity
//    latency) and with the motion integrated over held (dropped-out) velocities (nSigAdapt).
//  - options evaluated, OFF: angMimicVeto (a gradual 'recovery' while the fault's orientation offset persists is treated as
//    physical motion), jointDetect (a sub-threshold implausible step with a strong rotation jump starts a correction).
//  - decision telemetry (proposed vs applied correction, state, hypotheses, harm, angular cue) for the driver logs.
// asV10C4() switches every 1.0C.5 addition off and reproduces the frozen 1.0C.4 exactly (tested).
// ---- 1.0C.4 notes follow.
// 1.0C.4 (review 018) = 1.0C.3 with the NATIVE OFFSET separated from the APPLIED correction:
//  - estCorr is the 1.0C.3 episode estimate (all 1.0C.3 decisions unchanged); correction is what the driver applies.
//  - hy[] is an independent estimate of the native tracking offset b (raw = true + b): up to 4 weighted hypotheses, each
//    with an uncertainty radius. Every decision path updates it: confirmed discontinuities shift all hypotheses (onset,
//    stack, absorb, refinement, continuation, creep, gradual recovery, reciprocal/burst/revert/gap releases); an at-rest
//    step that no rule could judge splits each hypothesis in two (step is tracking / step is physical); a jump classified
//    as a return adds the 'back at the baseline' hypothesis; an exact reversal of the previous ambiguous step undoes the
//    split. Releasing a correction NEVER resets the native estimate (1.0C.3 forgot it on most release paths: diagnosed
//    case 340). Only a new tracking epoch (invalid/frozen pose, long gap, arming, reset) re-anchors the baseline.
//  - Output gate: the estimate is applied only if, for every plausible hypothesis, it cannot add error with respect to the
//    native pose: max_k(|b_k + c| - |b_k| + sigma_k) <= nHarmTol; otherwise the program abstains (output = native) and
//    keeps the estimate in shadow; it is applied again as soon as the evidence removes the harmful hypothesis.
//  - With one clean hypothesis (no ambiguity) the gate never acts: decisions and latency are those of 1.0C.3.
//  - Frozen pose while a correction is active: the estimate is kept in shadow (output = native while frozen) and the resume
//    is judged like a tracking gap (offset kept -> re-applied; native recovered -> released; ambiguous -> 0.8 guard as 1.0C.3).
// asV10C3() restores the frozen 1.0C.3 exactly (bit-identical, tested).
// ---- 1.0C.3 notes follow.
// 1.0C.3 (review 016) = 1.0C.2 with: (a) the segment latency estimate kept as TELEMETRY only (lagSegHat); the motion
// model uses the 1.0C.1 per-callback estimator again (lagSegUse=false), which removes the 1.0C.2 regressions;
// (b) latency-robust active decisions: before an active correction is changed by a window (gradual recovery/creep) or
// by a single callback (stack/absorb/release), the part of the evidence that a residual velocity latency in
// [-lagHat, lrMax] could explain along the net velocity change is removed (worst case over the nuisance latency);
// (c) a coherent-window ONSET must survive the same latency hypothesis (robustDetect; single-callback onsets unchanged);
// (d) a frozen pose (>= 8 identical positions, exactly-zero or identical velocities) is not tracking: 0.8 hard guard.
// Investigated and kept OFF (dev seed 1000, see report): latency-robust active decisions, rest-only and motion-deferred
// release, restore-after-release, segment-latency windows/model. asV10C2()/asV10C1() restore the frozen versions exactly.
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
#include <string>
#include <cstdlib>
struct V{double x=0,y=0,z=0;};
inline V operator+(V a,V b){return {a.x+b.x,a.y+b.y,a.z+b.z};}
inline V operator-(V a,V b){return {a.x-b.x,a.y-b.y,a.z-b.z};}
inline V operator*(V a,double s){return {a.x*s,a.y*s,a.z*s};}
inline double norm(V a){return std::sqrt(a.x*a.x+a.y*a.y+a.z*a.z);}
inline double dot(V a,V b){return a.x*b.x+a.y*b.y+a.z*b.z;}
inline bool finite(V a){return std::isfinite(a.x)&&std::isfinite(a.y)&&std::isfinite(a.z);}
// 1.0C.5 quaternions (w,x,y,z), Hamilton product; rotation vectors in degrees
struct Q{double w=1,x=0,y=0,z=0;};
inline Q qmul(Q a,Q b){return {a.w*b.w-a.x*b.x-a.y*b.y-a.z*b.z,a.w*b.x+a.x*b.w+a.y*b.z-a.z*b.y,a.w*b.y-a.x*b.z+a.y*b.w+a.z*b.x,a.w*b.z+a.x*b.y-a.y*b.x+a.z*b.w};}
inline Q qconj(Q a){return {a.w,-a.x,-a.y,-a.z};}
inline double qdot(Q a,Q b){return a.w*b.w+a.x*b.x+a.y*b.y+a.z*b.z;}
inline Q qexpv(V v){double a=norm(v);if(a<1e-12)return Q{};double s=std::sin(a*.5)/a;return {std::cos(a*.5),v.x*s,v.y*s,v.z*s};}   // v: rad
inline V qrotdeg(Q q){if(q.w<0)q={-q.w,-q.x,-q.y,-q.z};double s=std::sqrt(q.x*q.x+q.y*q.y+q.z*q.z);if(s<1e-12)return V{};double a=2*std::atan2(s,q.w)*57.29577951308232/s;return {q.x*a,q.y*a,q.z*a};}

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
 bool lagSegUse=false;         // 1.0C.3: false = segment estimate is telemetry only (lagSegHat); the model uses the 1.0C.1 estimator
 bool lagRobust=false; double lrMax=.08; bool lrIncreaseOnly=true;   // lrMax: latency hypothesis range [-lagHat, lrMax] s (robustDetect, options); .08 chosen on dev (H R288 A-N-LPF)
 bool segWin=false;            // 1.0C.3 option: recovery-window evidence compensated with the segment latency estimate (telemetry otherwise)
 bool restOnlyRec=false; double roSpeed=.25;   // 1.0C.3 option: gradual release with motion in the window only when at rest
 bool freezeSuspend=true;      // 1.0C.3: a frozen-pose signature is treated like an invalid pose (0.8 recovery guard)
 bool burstRelease=true;       // 1.0C.3: reverting burst callback releases in the same callback
 bool stepRelease=false;       // 1.0C.4: superseded by the native-offset gate (1.0C.3: true): an at-rest sub-threshold step the static rule cannot judge (history not quiet) releases an active correction
 bool revertRelease=true;      // 1.0C.3: in a static context, a reciprocal return releases even when the kinematic bound (long dt) hides it
 bool freezeNeedsHistory=true; // 1.0C.3: identical positions count only after the stream has shown jitter, zero/identical
                               // velocities only after a non-zero velocity was reported (drivers without velocity, synthetic tests)
 uint32_t fzPos=20,fzZero=8;   // suspend only on >=20 identical positions while |v|>5 cm/s, or >=8 exactly-zero velocities with a
                               // jittering position after motion (the real Quest never reports exact zero); held
                               // non-zero velocities are NOT used for suspend (the real capture repeats velocity values up to 3x)
 bool stillSuspend=true;uint32_t fzStill=12;   // 1.0C.3: >=12 identical positions (any velocity) after rest jitter was seen: frozen pose
 // 1.0C.3 dual hypothesis for gradual releases during motion: the release is committed (the safe direction), but if its
 // evidence was mostly explainable by velocity latency and the opposite residual follows within prMs (latency transients
 // telescope, a native recovery does not), the previous offset is restored. Only for episodes with a clean onset.
 bool restoreRel=false; double prMs=600, prMatch=.4, prExplain=.5, prMinMotion=.15, prMin=.6, prCos=.8;
 // 1.0C.4 native offset estimator and harm-bounded output (see header)
 bool nGate=true;              // false: output = internal estimate (1.0C.3)
 double nHarmTol=.006, nDrift=.010, nSig0=.003, nSigStep=.003, nMerge=.015, nWmin=.02, nZeroTol=.012, nZeroBoost=4, nRetW=.5;
 double nAmbMin=.015, nAmbK=1, nAmbAccel=50, nAmbNoiseK=6, nAmbP=.5,   // ambiguity is precautionary (never applies a correction): 50 m/s^2 unobserved acceleration
 nRevFrac=.35, nRevMs=2000;
 bool nMimicSplit=false; double nRecP=.7;   // option: a gradual release keeps the 'physical motion' hypothesis in shadow
 double nCommitMs=1500;        // > longest decision window (900 ms recovery)
 uint32_t nIdRun=8;           // >= 8 identical positions (both real captures: <= 6) followed by a jump consistent with the motion
                               // dead-reckoned over the run: the jump may be the resume of an undetected frozen pose -> ambiguous
 bool nSigMoment=true;         // merges keep the mixture's second moment (false = first draft: max(sig)+d/2)
 bool nSigQuadStep=true;       // step uncertainties in quadrature (false = first draft: linear)
 bool nEpochKeep=false;         // option (rejected on dev: stale hypotheses after unobservable changes while lost, 0.8 CSV test): keep earlier hypotheses
 bool freezeHold=true;
 // 1.0C.5 (review 021): angular cue (see header) and adaptive step uncertainty
 bool angUse=true;double angA=.30,angB=1.30,angZ=3.0,angQRef=.40,angLag=.08,angMaxStaleMs=100,angWHoldMs=50,angPStrong=.97,angRetTol=.35,angInconsW=.01;
 bool angReturnLik=true,angMimicVeto=false,jointDetect=false;double jointMin=.02;
 bool nSigAdapt=true;double nLagUnc=.08;         // active correction held across a frozen pose, resume judged like a tracking gap
 bool robustDetect=true;       // 1.0C.3: a coherent-window onset must survive the latency hypothesis (single-callback onsets unchanged)
 // 1.0C.3 motion-deferred release: a window whose evidence spans a motion onset/stop (speed change > mdDv, including the
 // vrMs after it) is not used; static evidence must see the reported velocity stay low for vrMs; the decision moves to a
 // rest-to-rest sum (from the last quiet rest to the next one), where velocity-latency transients have cancelled.
 bool motionDefer=false; double mdDv=.5, vrMs=60, vrSpeed=.25, mdRestMs=100, mdMaxMs=3000, mdQuietN=.003, mdMinSpd=.25;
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
 EV_GUARD=512,EV_GAPKEEP=1024,EV_GAPREL=2048,EV_DROPOUT=4096,EV_REARM=8192,EV_TIME=16384,EV_LOWSPEED=32768,EV_RESTORE=65536,EV_ABSTAIN=131072,EV_ANG=262144,EV_ROTRET=524288};   // 1.0C.5: strong orientation innovation; orientation returned to its pre-fault value
struct Filter{
 Params P;
 uint32_t ev=0;            // events of the last call (cleared by the caller before step/suspend)
 uint64_t duplicates=0,bursts=0,outOfOrder=0;
 double lagNum=0,lagDen=0,lagHat=0;uint32_t holdCount=0;uint64_t velHolds=0;   // r0 ~ lag * dv regression with forgetting
 V prev{},vel{},estCorr{},lastJump{},residual{};
 V correction{};           // 1.0C.4: APPLIED correction (output). estCorr = internal episode estimate (1.0C.3 'correction')
 // 1.0C.4 native offset hypotheses (independent of the applied correction)
 struct Hyp{V b{};double w=0,sig=0;bool inc=false;V aSum{};double aT=1e18;V ro{};bool rinc=false,roUnk=false;};   // roUnk: an unpaired orientation jump happened (orientation state unknown: no consistency test)   // rinc: judged an orientation-inconsistent return in this update (no return prior)   // 1.0C.5 ro: orientation jumps (deg, world) attributed to tracking   // inc: took the last ambiguous step as tracking;
 // aSum/aT: recent (uncommitted) ambiguous steps it took as tracking and the oldest one's time (a later window decision
 // over the same residuals must not count them twice)
 Hyp hy[4]{{V{},1.,.003,false,V{},1e18}};uint32_t nh=1,epoch=0,nState=0;   // nState: 0 CLEAN, 1 ACTIVE, 2 UNCOMPENSATED/AMBIGUOUS, 3 LOST
 uint64_t abstains=0,nSplits=0,nReturnsEv=0,nCollapses=0,nReversals=0,fzKept=0,fzReleased=0;
 V lastAmb{};double lastAmbT=-1e18;bool nTouched=false,abstaining=false;
 bool fzHold=false;double mvT=0,fzT0=0;V mvP{},mvV{},fzP0{},fzV0{};
 bool burstAbstain=false;uint32_t idRun=0;double idT0=0,nzT=-1e18;V idP0{},idV0{},nzP{},nzV{};bool nResumeAmb=false;uint64_t nResumeAmbs=0;
 // ---- 1.0C.5 angular cue (see header): per-callback innovation, consumed once by the hypothesis update of that callback
 bool angHave=false,angPend=false,angValid=false,angStrong=false,angEver=false;Q qRef{},accQ{};V wPrev{},lastNzW{},angVec{};
 double angTprev=0,angTref=0,dwMax=0,lastNzWT=-1e18,angInn=0,angEnv=0,angZnow=0,angZq99=.40;
 uint64_t angSamples=0,angStrongN=0,angInvalidN=0,angSplitsStrong=0,rotOnly=0,rotReturns=0,angInconsistent=0,jointDetects=0,mimicVetoes=0,jointCand=0,mimicCand=0;bool candJoint=false,candMimic=false;   // cand*: the OFF options' condition held (shadow evidence, no effect)
double rotReturnT=-1e18,angLastStrongT=-1e18;
 double sigNow=0;   // adaptive step uncertainty of this callback (nSigAdapt)
 double sigStep()const{return P.nSigAdapt?std::max(P.nSigStep,sigNow):P.nSigStep;}
 double angM()const{return std::max(1.,angZq99/P.angQRef);}
 double angTolFor(V oro,V rj)const{double env=angValid?angEnv:P.angA*angM();return std::max(std::max(P.angZ*env,P.angRetTol*std::max(norm(oro),norm(rj))),1.0);}
 V angTake(){if(!angPend)return V{};angPend=false;return angStrong?angVec:V{};}
 // a step that brings hypothesis h back to the native baseline while its orientation stays strongly offset is not a
 // full-pose return: that hypothesis loses weight (only when orientation evidence exists for this hand)
 void angRetCheck(Hyp& h,V oldB,V oro,V rj){
  if(!P.angUse||!P.angReturnLik||!angEver||h.roUnk)return;
  if(norm(oldB)>P.nZeroTol&&norm(h.b)<=P.nZeroTol&&norm(h.ro)>angTolFor(oro,rj)){h.w*=P.angInconsW;h.rinc=true;angInconsistent++;}
 }
 void angReset(){angHave=false;angPend=false;angValid=false;angStrong=false;}
 void angStep(Q q,V w,double t,bool ok){   // orientation (driver space) and angular velocity (body frame, rad/s)
  angValid=false;angStrong=false;angPend=false;angVec={};angInn=0;angZnow=0;
  if(!P.angUse)return;
  double n=std::sqrt(qdot(q,q));
  if(!ok||!(n>.95&&n<1.05)||!std::isfinite(n)||!finite(w)){if(ok)angInvalidN++;angHave=false;return;}
  q={q.w/n,q.x/n,q.y/n,q.z/n};
  if(norm(w)<1e-9){if(t-lastNzWT<=P.angWHoldMs)w=lastNzW;else{angHave=false;return;}}else{lastNzW=w;lastNzWT=t;}   // exactly-zero angular velocity: brief hold, then no cue
  if(!angHave){angHave=true;qRef=q;accQ=Q{};angTprev=t;angTref=t;wPrev=w;dwMax=0;return;}
  double dt=t-angTprev;
  if(dt<0||dt>40){qRef=q;accQ=Q{};angTprev=t;angTref=t;wPrev=w;dwMax=0;return;}
  dwMax=std::max(dwMax,norm(w-wPrev));accQ=qmul(accQ,qexpv((w+wPrev)*(.0005*dt)));wPrev=w;angTprev=t;
  if(std::fabs(qdot(q,qRef))>1-1e-12){if(t-angTref>P.angMaxStaleMs){qRef=q;accQ=Q{};angTref=t;dwMax=0;}return;}   // orientation not updated yet
  V rv=qrotdeg(qmul(q,qconj(qmul(qRef,accQ))));   // residual rotation, world frame
  double inn=std::max(0.,norm(rv)-P.angLag*dwMax*57.29577951308232);
  double env0=P.angA+P.angB*norm(w);double z0=inn/env0;
  angZq99*=z0>angZq99?1+.99*.01:1-.01*.01;angZq99=std::min(std::max(angZq99,.05),20.);   // online p99 of the normalised innovation
  angEnv=env0*angM();angInn=inn;angZnow=inn/angEnv;angVec=rv;angValid=true;angEver=true;angSamples++;angPend=true;
  angStrong=angZnow>=P.angZ;if(angStrong){angStrongN++;angLastStrongT=t;}
  qRef=q;accQ=Q{};angTref=t;dwMax=0;
 }
 // decision telemetry for the driver logs (1.0C.5): proposed (estCorr) vs applied (correction), hypotheses, harm, cue
 double lastHarm=0;
 void nStep(V d,double t){if(nResumeAmb)nAmb(d,P.nAmbP,t);else nConfirm(d);}   // a judged step: ambiguous right after a possible frozen run
 void nEpoch(){nh=1;hy[0]=Hyp{V{},1.,P.nSig0,false,V{},1e18};lastAmb={};lastAmbT=-1e18;epoch++;}
 // A new tracking epoch (invalid/frozen pose, long gap, arming, reset) invalidates the reference: the baseline is
 // re-anchored to the native pose after re-arming. Option nEpochKeep (off): keep earlier non-zero hypotheses next to the
 // baseline; rejected on dev (native changes while lost are unobservable, so kept hypotheses go stale and block valid
 // corrections: 0.8 CSV test 'new fault corrected after rearm'); A2-GAP-REARM then shows the cost (report).
 void nEpochAt(uint32_t kind){
  if(kind!=1||!P.nEpochKeep||!nUncomp()){nEpoch();return;}
  Hyp h[5];unsigned m=0;for(unsigned k=0;k<nh;k++){h[m]=hy[k];h[m].w*=.5;h[m].sig=sAdd(h[m].sig,P.nSigStep);h[m].inc=false;h[m].aSum={};h[m].aT=1e18;m++;}
  h[m++]=Hyp{V{},.5,P.nSig0,false,V{},1e18};nCompact(h,m);lastAmb={};lastAmbT=-1e18;epoch++;
 }
 // per-hypothesis uncertainty: independent step-estimate errors add in quadrature (nSigQuadStep) and a merge keeps the
 // mixture's second moment (nSigMoment). The first 1.0C.4 draft added them linearly and merged with max(sig)+d/2: sigma
 // grew with every split/merge cycle even when the steps reversed exactly (unit test: ~1 m after 600 reversed steps,
 // correction abstained in 275 of 300 cycles), so settled corrections were abstained (dev seed A-F-*-MIMIC, sigma 84 mm).
 // Its lower harm in the RECOV classes came from that inflation; the trade-off is reported (ablation C4:sigDraft).
 double sAdd(double s,double d)const{return P.nSigQuadStep?std::sqrt(s*s+d*d):s+d;}
 void nCompact(Hyp* h,unsigned m){
  for(unsigned i=0;i<m;){if(m>1&&h[i].w<.5*P.nWmin){h[i]=h[m-1];m--;}else i++;}
  auto mergeIJ=[&](unsigned i,unsigned j){double w=h[i].w+h[j].w;double d=norm(h[i].b-h[j].b);
   double wi=w>0?h[i].w/w:.5,wj=1-wi;V b=h[i].b*wi+h[j].b*wj;
   double sg=P.nSigMoment?std::sqrt(wi*h[i].sig*h[i].sig+wj*h[j].sig*h[j].sig+wi*wj*d*d):std::max(h[i].sig,h[j].sig)+.5*d;
   h[i]=Hyp{b,w,sg,h[i].inc||h[j].inc,h[i].aSum*wi+h[j].aSum*wj,std::min(h[i].aT,h[j].aT),h[i].ro*wi+h[j].ro*wj,h[i].rinc&&h[j].rinc,h[i].roUnk||h[j].roUnk};h[j]=h[m-1];m--;};
  for(bool again=true;again;){again=false;
   for(unsigned i=0;i<m&&!again;i++)for(unsigned j=i+1;j<m&&!again;j++)if(norm(h[i].b-h[j].b)<=P.nMerge){mergeIJ(i,j);again=true;}}
  while(m>4){unsigned bi=0,bj=1;double bd=1e9;for(unsigned i=0;i<m;i++)for(unsigned j=i+1;j<m;j++){double d=norm(h[i].b-h[j].b);if(d<bd){bd=d;bi=i;bj=j;}}mergeIJ(bi,bj);}
  double sw=0;for(unsigned i=0;i<m;i++)sw+=h[i].w;
  if(m==0||sw<=0){nh=1;hy[0]=Hyp{V{},1.,P.nSig0,false,V{},1e18};return;}
  nh=m;for(unsigned i=0;i<m;i++){hy[i]=h[i];hy[i].w/=sw;}
 }
 void nSnap(){   // hypotheses back at the baseline are the clean state; a dominant hypothesis collapses the set
  Hyp h[4];unsigned m=nh;for(unsigned k=0;k<m;k++){h[k]=hy[k];if(norm(h[k].b)<=P.nZeroTol){h[k].b={};h[k].sig=P.nSig0;}}
  nCompact(h,m);
  for(unsigned k=0;k<nh;k++)if(nh>1&&hy[k].w>=.97){Hyp keep=hy[k];keep.w=1;nh=1;hy[0]=keep;nCollapses++;break;}
 }
 void nConfirm(V d){   // a discontinuity accepted as tracking: the native offset changed by d under every hypothesis
  nTouched=true;V rj=angTake();for(unsigned k=0;k<nh;k++){V ob=hy[k].b,oro=hy[k].ro;hy[k].b=hy[k].b+d;hy[k].ro=hy[k].ro+rj;hy[k].sig=sAdd(hy[k].sig,sigStep());angRetCheck(hy[k],ob,oro,rj);}
  if(nh>1){bool any=false;for(unsigned k=0;k<nh;k++)if(!hy[k].rinc&&norm(hy[k].b)<=std::max(P.nZeroTol,.3*norm(d))){hy[k].w*=P.nZeroBoost;any=true;}
   if(any){double sw=0;for(unsigned k=0;k<nh;k++)sw+=hy[k].w;for(unsigned k=0;k<nh;k++)hy[k].w/=sw;}}
  for(unsigned k=0;k<nh;k++)hy[k].rinc=false;
  nSnap();
 }
 void nAmb(V d,double p,double t){   // an at-rest step no rule could judge: tracking (p) or physical (1-p)
  nTouched=true;bool strong=angPend&&angStrong;V rj=angTake();if(strong){p=std::max(p,P.angPStrong);angSplitsStrong++;}
  if(t-lastAmbT<=P.nRevMs&&norm(lastAmb)>0&&norm(d+lastAmb)<=P.nRevFrac*norm(lastAmb)){   // exact reversal: same kind as the previous one
   for(unsigned k=0;k<nh;k++){if(hy[k].inc){hy[k].b=hy[k].b+d;hy[k].aSum=hy[k].aSum+d;}hy[k].inc=false;}lastAmb={};lastAmbT=-1e18;nReversals++;nSnap();return;}
  Hyp h[8];unsigned m=0;
  for(unsigned k=0;k<nh;k++){h[m++]=Hyp{hy[k].b,hy[k].w*(1-p),hy[k].sig,false,hy[k].aSum,hy[k].aT,hy[k].ro};h[m]=Hyp{hy[k].b+d,hy[k].w*p,sAdd(hy[k].sig,sigStep()),true,hy[k].aSum+d,std::min(hy[k].aT,t),hy[k].ro+rj};angRetCheck(h[m],hy[k].b,hy[k].ro,rj);m++;}
  nCompact(h,m);for(unsigned k=0;k<nh;k++)hy[k].rinc=false;lastAmb=d;lastAmbT=t;nSplits++;nSnap();
 }
 void nWin(V S,double ws,double t){   // window decision over residuals since ws: per hypothesis, minus the ambiguous steps it already took
  if(nResumeAmb){nAmb(S,P.nAmbP,t);return;}
  nTouched=true;Hyp h[8];unsigned m=0;V rj=angTake();
  for(unsigned k=0;k<nh;k++){bool has=norm(hy[k].aSum)>1e-9;
   if(!has||hy[k].aT>=ws-1e-9){h[m]=Hyp{hy[k].b-hy[k].aSum+S,hy[k].w,sAdd(hy[k].sig,sigStep()),false,V{},1e18,hy[k].ro+rj};angRetCheck(h[m],hy[k].b,hy[k].ro,rj);m++;}   // window covers the steps it took
   else{h[m]=Hyp{hy[k].b+S,hy[k].w*.5,sAdd(hy[k].sig,sigStep()),false,V{},1e18,hy[k].ro+rj};angRetCheck(h[m],hy[k].b,hy[k].ro,rj);m++;h[m]=Hyp{hy[k].b-hy[k].aSum+S,hy[k].w*.5,sAdd(hy[k].sig,sigStep()),false,V{},1e18,hy[k].ro+rj};angRetCheck(h[m],hy[k].b,hy[k].ro,rj);m++;}}   // unknown overlap: both
  nCompact(h,m);
  if(nh>1){bool any=false;for(unsigned k=0;k<nh;k++)if(!hy[k].rinc&&norm(hy[k].b)<=std::max(P.nZeroTol,.3*norm(S))){hy[k].w*=P.nZeroBoost;any=true;}
   if(any){double sw=0;for(unsigned k=0;k<nh;k++)sw+=hy[k].w;for(unsigned k=0;k<nh;k++)hy[k].w/=sw;}}
  for(unsigned k=0;k<nh;k++)hy[k].rinc=false;
  nSnap();
 }
 void nAddZero(double w){   // independent evidence (dead-reckoned return) that the stream is back at its baseline
  nTouched=true;Hyp h[5];unsigned m=0;for(unsigned k=0;k<nh;k++){h[m]=hy[k];h[m].w*=(1-w);m++;}h[m++]=Hyp{V{},w,P.nSig0,0};
  nCompact(h,m);nReturnsEv++;nSnap();
 }
 // worst added error over the plausible hypotheses, with each one's uncertainty plus nDrift: native changes below the
 // ambiguity floor are not seen, so a correction is applied only with that much margin (dev seed, A2-LONG-PENDING)
 double nHarm(V c)const{double h=-1e9;for(unsigned k=0;k<nh;k++)if(hy[k].w>=P.nWmin)h=std::max(h,norm(hy[k].b+c)-norm(hy[k].b)+hy[k].sig+P.nDrift);return h;}
 bool nUncomp()const{for(unsigned k=0;k<nh;k++)if(hy[k].w>=P.nWmin&&norm(hy[k].b)>P.nZeroTol)return true;return false;}
 double nOffsetMax()const{double m=0;for(unsigned k=0;k<nh;k++)if(hy[k].w>=P.nWmin)m=std::max(m,norm(hy[k].b));return m;}
 double nSigMax()const{double m=0;for(unsigned k=0;k<nh;k++)m=std::max(m,hy[k].sig);return m;}
 void finish(){
  if(fzHold||burstAbstain){correction={};}   // burst: provisional abstention (see step0); frozen pose: the native output is frozen too; holding could add up to |offset| if the hand moves (shadow until the resume test)
  else if(!P.nGate){correction=estCorr;abstaining=false;}
  else if(norm(estCorr)>1e-12&&(lastHarm=nHarm(estCorr))>P.nHarmTol){if(!abstaining){abstains++;ev|=EV_ABSTAIN;}abstaining=true;correction={};}
  else{abstaining=false;correction=estCorr;}
  nState=(fzHold||(recovering&&guard!=2))?3:norm(correction)>1e-12?1:nUncomp()||abstaining?2:0;
 }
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
 double lagSegNum=0,lagSegDen=0,lagSegHat=0;V lastDv{};uint64_t lagExplained=0,freezeGuards=0;   // 1.0C.3 telemetry / counters
 bool epClean=false,prOn=false;V prS{},prSum{},prB{};double prT=-1e18;uint64_t restores=0;bool skipTail=false;
 bool motOn=false;V motSum{};double motPath=0,motT0=0,motMax=0,qSince=0;uint64_t restDecisions=0;
 bool jitSeen=false,velSeen=false,restJit=false;uint32_t posRun=0,zeroRun=0,stillRun=0,restJitN=0,zigRun=0;V dPrev{};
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

 void clearHistory(){head=count=0;motOn=false;}
 void clearAnchors(){ah=ac=0;integrated={};}
 void remember(V p,double t){anchors[ah]={t,p,integrated};ah=(ah+1)%64;ac=std::min(ac+1,64u);}
 void push(double t,double dt,double n,double path,V r){hist[head]={t-dt,t,n,path,r,velStart,std::max(norm(vel),norm(velStart))};head=(head+1)%64;count=std::min(count+1,64u);}
 V velStart{}; // velocity at the start of the current slice (set by step)
 void reset(){Params p=P;*this=Filter{};P=p;}
 void endEpisode(){active=false;estCorr={};firstJump={};refinement={};creepSum={};contSum={};episode=0;lastCont=0;stackCount=0;}
 // kind 1: hard guard (0.8 semantics). kind 2: soft guard after clean native recovery. kind 3: arming.
 void suspend(double t,uint32_t kind=1){
  if(!recovering)recoveries++;
  if(kind==2&&!P.softGuard)kind=1;   // without the soft guard a native recovery uses the 0.8 guard
  double ms=kind==2?P.softMs:kind==3?P.armMs:P.hardMs;
  if(!recovering||guard!=1||kind==1){guard=kind;until=t+ms;}
  else until=std::max(until,t+ms);
  recovering=true;stableSince=0;have=false;clearHistory();clearAnchors();clearBuckets();endEpisode();reason=6;ev|=EV_GUARD;if(kind!=2){lsClear();prOn=false;}
  if(kind!=2){nEpochAt(kind);fzHold=false;}   // 1.0C.4: new tracking epoch (see nEpochAt)
  finish();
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
    double snr=P.robustDetect?norm(robustL(sum,vel-s.v0)):sn;
    if(age>=24&&sn>=window+P.windowPathK*travel&&snr>=window+P.windowPathK*travel&&sn<=.45&&length>0&&sn/length>=.82){candidate=sum;span=age;break;}
   }
  }
  if(!span){remember(p,t);return false;}
  if(lsJ&&n<instant&&t-leftoverT<=20000&&norm(r+leftover)<=std::max(.012,.35*norm(leftover))){   // native return of a released leftover
   blocked++;reason=15;returns++;ev|=EV_RETURN;leftover={};leftoverT=-1e18;clearHistory();clearAnchors();nConfirm(r);return false;}
  V refined;bool agreed=consensus(p,candidate,t,dt,refined);if(agreed)candidate=refined;
  if(instantOnly&&P.softConsensus&&!agreed){blocked++;reason=3;ev|=EV_BLOCK;clearHistory();if(lsRest)nAmb(candidate,P.nAmbP,t);return false;} // soft guard: need anchors that agree
  // A jump that brings the raw stream back onto its own 4 s dead-reckoned trajectory is most likely
  // the native recovery of an earlier uncorrected displacement (missed onset, drift): never 'correct' it.
  if(looksLikeReturn(candidate,t)){blocked++;reason=15;returns++;ev|=EV_RETURN;clearHistory();clearAnchors();
   nConfirm(candidate);nAddZero(P.nRetW);return false;}   // 1.0C.4: a tracking step either way; the dead-reckoned return adds the 'back at baseline' hypothesis
  if(finite(candidate)&&norm(candidate)<=.45){
   if(span>dt+1e-9)nWin(candidate,t-span,t);else nStep(candidate,t);estCorr=candidate*(-1);firstJump=candidate;refinement={};creepSum={};contSum={};episode=t;lastCont=t;stackCount=0;active=true;
   lastJump=candidate;lastWindow=span;applied++;reason=2;clearBuckets();ev|=EV_DETECT;if(lsJ&&n<instant){ev|=EV_LOWSPEED;lowSpeedEvents++;reason=16;}
   epClean=speed<=.3&&norm(lastDv)*P.lrMax<=.3*norm(candidate);prOn=false;   // 1.0C.3: onset not explainable by latency
  }else{blocked++;reason=3;ev|=EV_BLOCK;}
  clearHistory();clearAnchors();(void)speed;
  return active;
 }

 // 1.0C.3: remove from evidence S the part a residual velocity latency L in [-lagHat, lrMax] could explain along dv.
 V robustL(V S,V dv)const{double dd=dot(dv,dv);if(dd<1e-8)return S;double L=dot(S,dv)/dd;L=std::min(P.lrMax,std::max(-std::max(0.,lagHat),L));return S-dv*L;}
 V robust(V S,V dv)const{
  if(!P.lagRobust)return S;double dd=dot(dv,dv);if(dd<1e-8)return S;
  double L=dot(S,dv)/dd;L=std::min(P.lrMax,std::max(-std::max(0.,lagHat),L));return S-dv*L;
 }
 // returns true if a rest-to-rest decision (absorb/release) was taken in this callback
 bool motionTrack(V p,V r,double n,double t,double speed,double path){
  bool quietNow=speed<=P.lsSpeed&&n<P.mdQuietN;
  if(!motOn){if(!quietNow){motOn=true;motSum=r;motPath=path;motT0=t;motMax=speed;qSince=0;}return false;}
  motSum=motSum+r;motPath+=path;motMax=std::max(motMax,speed);
  if(t-motT0>P.mdMaxMs){motOn=false;return false;}
  if(!quietNow){qSince=0;return false;}
  if(!qSince)qSince=t;
  if(t-qSince<P.mdRestMs)return false;
  motOn=false;if(motMax<=P.mdMinSpd)return false;          // no real motion: static evidence is handled by windows / lsJ
  V b=estCorr*(-1);double bn=norm(b),sn=norm(motSum);
  if(!(sn>=std::min(P.recMin,.6*bn)+P.recPathK*motPath&&dot(motSum,b)<-P.recCos*sn*bn))return false;
  V nb=b+motSum;double relTol=std::max(P.releaseAbs,std::min(P.releaseRelMax,P.releaseRel*norm(firstJump)));
  restDecisions++;
  nWin(motSum,motT0,t);
  if(norm(nb)<relTol||dot(nb,b)<=0){released++;suspend(t,2);if(P.lowSpeed){leftover=nb;leftoverT=t;}reason=19;ev|=EV_RELEASE;return true;}
  estCorr=nb*(-1);absorbed++;reason=19;ev|=EV_ABSORB;clearHistory();remember(p,t);return true;
 }
 void activeStep(V p,V r,double n,double dt,double t,double speed,double path,uint32_t mode){
  double instant=mode==2?P.instantH:P.instantA;
  if(P.motionDefer&&n<instant&&!lsJ&&motionTrack(p,r,n,t,speed,path))return;
  V b=estCorr*(-1);
  // 1.0C.3: release is the safe direction. A sub-threshold callback that takes the stream back to its pre-episode
  // position in a static context releases at once, even when its interval is too long for the static onset rule
  // (dev seed, A-F-LOW-SPIKE at R288: 18 ms interval, 41 mm kept for 7.6 ms after the native return).
  if(P.revertRelease&&!lsJ&&lsCtx&&n<instant&&n>=P.lsMinAligned){double tol=std::max(P.releaseAbs,std::min(P.recipTol,.35*norm(b)));
   if(norm(b+r)<=tol){nStep(r,t);released++;V lo=b+r;suspend(t,2);if(P.lowSpeed){leftover=lo;leftoverT=t;}reason=7;ev|=EV_RELEASE;return;}}
  // 1.0C.3 watchdog: the stream stepped (hand still, kinematically implausible) but the static rule cannot judge it;
  // keeping the old correction may now add error (dev seed, A-F-SMALL-SERIES: +11.5 mm); releasing never can.
  // Only when keeping can be worse than native under the tracking-step hypothesis (|b+r| < |r| + 1 cm): a step along
  // the bias (multi-frame onset, growth) keeps the correction (dev seed, F-MULTIFRAME).
  if(P.stepRelease&&lsStep&&!lsJ&&n<instant&&norm(b+r)<n+.01){nAmb(r,P.nAmbP,t);stepReleases++;released++;V lo=b+r;suspend(t,2);if(P.lowSpeed){leftover=lo;leftoverT=t;}reason=20;ev|=EV_RELEASE;return;}
  if(P.lagRobust&&n>=instant&&!lsJ&&(!P.lrIncreaseOnly||dot(r,b)>0)){   // a change of an active correction must survive the latency hypothesis
   V rr=robust(r,lastDv);
   if(norm(rr)<instant){blocked++;lagExplained++;reason=17;ev|=EV_BLOCK;push(t,dt,norm(rr),path,rr);clearAnchors();return;}
  }
  if(n>=instant||lsJ){
   prOn=false;
   if(lsJ&&n<instant){
    ev|=EV_LOWSPEED;lowSpeedEvents++;
    // a sub-threshold displacement that brings the stream back near its pre-episode position is a release
    // (transient spike reverting, small native recovery), never a fresh onset of the reverse jump
    double tol=std::max(P.releaseAbs,std::min(P.recipTol,.35*norm(b)));
    if(norm(b+r)<=tol){nStep(r,t);released++;V lo=b+r;suspend(t,2);leftover=lo;leftoverT=t;reason=7;ev|=EV_RELEASE;return;}
   }
   bool sub=lsJ&&n<instant;   // sub-threshold: the absolute 4.5 cm reciprocal tolerance of 0.9 is not used (too lax for 3-7 cm events)
   if(P.freshBelow>0&&norm(b)<P.freshBelow){   // leftover of a recovered episode: a new jump is a fresh onset, not a stack
    released++;ev|=EV_RELEASE;if(P.lowSpeed){leftover=b;leftoverT=t;}endEpisode();clearHistory();
    detect(p,r,n,dt,t,speed,path,mode,true);return;
   }
   V nb=b+r;
   if(!sub&&norm(nb)<=P.recipTol){nStep(r,t);released++;suspend(t,2);if(P.lowSpeed){leftover=nb;leftoverT=t;}reason=7;ev|=EV_RELEASE;return;}            // reciprocal native recovery
   if(P.partialRecovery&&dot(r,b)<0&&norm(nb)<norm(b)-.01){                       // partial native recovery
    nStep(r,t);estCorr=nb*(-1);absorbed++;reason=12;ev|=EV_ABSORB;clearHistory();
    if(norm(nb)<P.releaseAbs){released++;suspend(t,2);if(P.lowSpeed){leftover=nb;leftoverT=t;}reason=7;ev|=EV_RELEASE;}
    return;
   }
   if(P.stack&&stackCount<P.maxStack&&speed<=P.stackMaxSpeed&&norm(nb)<=.45){      // second discontinuity
    V jump=r,refined;if(consensus(p,r,t,dt,refined))jump=refined;
    nb=b+jump;
    if(norm(nb)<=.45){nStep(jump,t);estCorr=nb*(-1);stackCount++;stacked++;applied++;lastJump=jump;lastWindow=dt;reason=13;ev|=EV_STACK;clearHistory();clearAnchors();prOn=false;return;}
   }
   blocked++;reason=9;ev|=EV_BLOCK;clearHistory();if(lsRest)nAmb(r,P.nAmbP,t);return;
  }
  // 0.9 refinement: small aligned continuation in the first 100 ms (kept unchanged).
  if(t-episode<=100&&n>=.003&&n<=.035&&speed<.12&&dot(r,firstJump)>.8*n*norm(firstJump)){
   V nextRef=refinement+r;
   if(norm(nextRef)<=.025&&norm(estCorr-r)<=.45){nConfirm(r);estCorr=estCorr-r;refinement=nextRef;reason=8;ev|=EV_REFINE;clearHistory();remember(p,t);return;}
  }
  // Continuation of a jump that is still in progress (multi-pose onset): per-pose residuals aligned with
  // the detected jump, shortly after detection and without pauses. Bounded by the jump itself.
  if(P.continuation&&t-episode<=P.contMs&&t-lastCont<=P.contGapMs&&n>=P.contMin&&n<=P.contMax&&dot(r,firstJump)>=P.contCos*n*norm(firstJump)){
   V next=contSum+r;
   if(norm(next)<=P.contRel*norm(firstJump)&&norm(b+r)<=.45){nConfirm(r);estCorr=estCorr-r;contSum=next;lastCont=t;continued++;reason=14;ev|=EV_CONT;clearHistory();remember(p,t);return;}
  }
  // Coherent window while active: gradual native recovery (towards zero) or bounded creep.
  // All windows up to the horizon are evaluated and the one explaining the most motion wins, so a
  // recovery is absorbed in one decision instead of a first short slice.
  push(t,dt,n,path,r);
  V S{};double len=0,travel=0;double wmax=std::max(P.recWinMs,P.creep?P.creepMs:0.);
  V bestRec{},bestCreep{};double bestRecGain=0,bestCreepLen=0;V bestDv{};double bestWspd=0,bestRecStart=t,bestCreepStart=t;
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
  double tailMax=speed;unsigned jv=0;   // 1.0C.3: reported speed during the last vrMs (velocity response to the evidence)
  if(P.motionDefer)for(;jv<count;jv++){const auto& s=hist[(head+63-jv)%64];if(t-s.end>=P.vrMs)break;tailMax=std::max(tailMax,s.spd);}
  double wmin=1e9;
  for(unsigned j=0;j<count;j++){
   const auto& s=hist[(head+63-j)%64];
   double age=t-s.start;if(age>wmax)break;
   S=S+s.r;len+=s.n;travel+=s.path;wspd=std::max(wspd,s.spd);wmin=std::min(wmin,s.spd);double sn=norm(S);
   if(age<24||len<=0||sn<=0||len<minNeed)continue;              // |S|<=sum|r|: no threshold can pass yet
   double lagTol=P.recDvK*norm(vel-s.v0);   // residual a lagging velocity would create
   V Sc=S;if(P.segWin&&lagSegDen>=P.lagMinExcite)Sc=S-(vel-s.v0)*(lagSegHat-lagHat);   // option: segment-latency compensated evidence
   V Sx=(P.lrIncreaseOnly||!P.lagRobust)?Sc:robust(Sc,vel-s.v0);double sx=norm(Sx);   // recovery evidence (robust only if not increase-only)
   V Sxc=P.lagRobust?robust(Sc,vel-s.v0):Sc;double sxc=norm(Sxc);                    // creep (increase) evidence
   if(P.restOnlyRec&&wspd>P.roSpeed&&speed>P.lsSpeed)continue;   // option: motion inside the window -> decide only at rest
   double coh=sx/len;
   bool confirmed=true;
   if(P.confirmRec==1)confirmed=(wspd<P.staticSpeed&&age>=P.staticMs)||(quiet&&qlen<=P.quietFrac*sn&&age>P.quietMs);
   if(P.confirmRec==2){
    if(j<jr||age<Tc+24){confirmed=false;}
    else{V So=S-Sr;double so=norm(So);confirmed=so>0&&dot(Sr,So)>=-P.confirmRev*so*so;}
   }
   bool deferred=P.motionDefer&&(std::max(wspd,tailMax)-wmin>P.mdDv||(wspd<=P.lsPreSpeed&&(j<jv||tailMax>P.vrSpeed)));
   if(P.gradualRecovery&&confirmed&&!deferred&&age<=P.recWinMs&&coh>=P.recCoh&&sx>=std::min(P.recMin,.6*bn)+P.recPathK*travel+lagTol&&dot(Sx,b)<-P.recCos*sx*bn){
    double gain=-dot(Sx,b)/bn;if(gain>bestRecGain){bestRecGain=gain;bestRec=Sx;bestDv=vel-s.v0;bestWspd=wspd;bestRecStart=s.start;}
   }
   if(P.creep&&t-episode<=P.creepMs&&wspd<(P.confirmRec==1?P.staticSpeed:P.creepSpeed)&&(P.confirmRec!=1||age>=100)&&confirmed&&sxc/len>=P.creepCoh&&sxc>=P.creepMin+P.recPathK*travel+lagTol&&dot(Sxc,firstJump)>=P.creepCos*sxc*norm(firstJump)){
    double cap=std::min(P.creepMax,P.creepRel*norm(firstJump));
    if(norm(creepSum+refinement+Sxc)<=cap&&norm(b+Sxc)<=.45&&sxc>bestCreepLen){bestCreepLen=sxc;bestCreep=Sxc;bestCreepStart=s.start;}
   }
  }
  if(bestRecGain>0){
   if(P.angUse&&angOffsetPending()){mimicCand++;candMimic=true;
    if(P.angMimicVeto){   // 1.0C.5 option: the fault's orientation offset persists -> physical motion
     nAmb(bestRec,.5,t);mimicVetoes++;blocked++;reason=25;ev|=EV_BLOCK;clearHistory();remember(p,t);return;}}
   V nb=b+bestRec;
   // 1.0C.3: ambiguous evidence (motion in the window, mostly explainable by latency, clean onset) keeps the alternative hypothesis
   bool amb=P.restoreRel&&epClean&&bestWspd>P.prMinMotion&&norm(robustL(bestRec,bestDv))<=P.prExplain*norm(bestRec);
   double relTol=std::max(P.releaseAbs,std::min(P.releaseRelMax,P.releaseRel*norm(firstJump)));
   bool clean=epClean;V fj=firstJump;
   if(P.nMimicSplit&&bestWspd>P.prMinMotion)nAmb(bestRec,P.nRecP,t);else nWin(bestRec,bestRecStart,t);   // option: keep the 'physical motion' hypothesis
   if(norm(nb)<relTol||dot(nb,b)<=0){released++;suspend(t,2);if(P.lowSpeed){leftover=nb;leftoverT=t;}reason=7;ev|=EV_RELEASE;
    if(amb){prOn=true;prS=bestRec;prSum={};prT=t;prB=b;epClean=clean;firstJump=fj;}return;}
   estCorr=nb*(-1);absorbed++;reason=12;ev|=EV_ABSORB;clearHistory();remember(p,t);
   if(amb){prOn=true;prS=bestRec;prSum={};prT=t;prB=b;}
   return;
  }
  if(bestCreepLen>0){nWin(bestCreep,bestCreepStart,t);estCorr=estCorr-bestCreep;creepSum=creepSum+bestCreep;creeps++;reason=8;ev|=EV_CREEP;clearHistory();remember(p,t);return;}
  remember(p,t);
 }

 void step(V p,V v,double t,uint32_t mode){angPend=false;angValid=false;angStrong=false;candJoint=false;candMimic=false;sigNow=0;nTouched=false;burstAbstain=false;step0(p,v,t,mode);finish();}
 // 1.0C.5: same, with the controller orientation (driver space) and angular velocity (body frame, rad/s); ok=false: no cue
 void stepPose(V p,V v,double t,uint32_t mode,Q q,V w,bool ok){
  if(!mode){reset();return;}
  angStep(q,w,t,ok);candJoint=false;candMimic=false;sigNow=0;nTouched=false;burstAbstain=false;step0(p,v,t,mode);angTail(t);finish();
 }
 // a strong orientation jump that no hypothesis update consumed: a tracking event in orientation under every hypothesis
 void angTail(double t){
  if(!angPend)return;angPend=false;if(!angStrong)return;
  ev|=EV_ANG;rotOnly++;unsigned d=0;for(unsigned k=1;k<nh;k++)if(hy[k].w>hy[d].w)d=k;
  V oro=hy[d].ro;double tol=angTolFor(oro,angVec);
  // a jump that returns a hypothesis' known orientation offset is paired; otherwise it may be the return of an offset whose
  // onset was not seen (e.g. a rotation glitch during fast motion, below the cue): that hypothesis' orientation becomes unknown
  for(unsigned k=0;k<nh;k++){double tk=angTolFor(hy[k].ro,angVec);if(!(norm(hy[k].ro)>tk&&norm(hy[k].ro+angVec)<=tk))hy[k].roUnk=true;hy[k].ro=hy[k].ro+angVec;}
  if(norm(oro)>tol&&norm(hy[d].ro)<=tol){rotReturns++;rotReturnT=t;ev|=EV_ROTRET;}
 }
 bool angOffsetPending()const{if(!angEver||!nh)return false;unsigned d=0;for(unsigned k=1;k<nh;k++)if(hy[k].w>hy[d].w)d=k;return norm(hy[d].ro)>std::max(2.0,P.angZ*P.angA*angM());}
 bool angIsReturn()const{if(!angStrong)return false;for(unsigned k=0;k<nh;k++){double tol=angTolFor(hy[k].ro,angVec);if(norm(hy[k].ro)>tol&&norm(hy[k].ro+angVec)<=tol)return true;}return false;}
 // decision telemetry snapshot (driver logs): hypotheses as weights, offsets (m), sigma (m) and orientation state (deg)
 struct NSnap{uint32_t nh=0;float w[4]{},sig[4]{};V b[4]{},ro[4]{};};
 void snap(NSnap& o)const{o.nh=nh;for(unsigned k=0;k<4;k++){if(k<nh){o.w[k]=float(hy[k].w);o.sig[k]=float(hy[k].sig);o.b[k]=hy[k].b;o.ro[k]=hy[k].ro;}else{o.w[k]=0;o.sig[k]=0;o.b[k]={};o.ro[k]={};}}}
 void step0(V p,V v,double t,uint32_t mode){
  if(!mode){reset();return;}
  if(!finite(p)||!finite(v)||!std::isfinite(t)){suspend(t,1);return;}
  if(!started){started=true;if(P.armGate){suspend(t,3);recoveries=0;}}
  double dt=t-last;
  if(!have){prev=p;vel=v;last=t;have=true;if(!recovering)remember(p,t);return;}
  // Callback time hygiene: out-of-order and duplicate/burst callbacks never become the baseline, so the next
  // residual is computed over a consistent interval (no artificial jump, no artificial gap).
  if(dt<0){outOfOrder++;ev|=EV_TIME;return;}
  if(dt<=0||dt<P.minDtMs){if(norm(p-prev)<1e-7)duplicates++;else bursts++;ev|=EV_TIME;
   // 1.0C.3: a burst callback that brings the stream back to its pre-episode position releases at once (the safe
   // direction); waiting for the next accepted callback left one callback of harm (dev seed, A-F-LOW-SPIKE)
   if(P.burstRelease&&active&&!recovering){V d=p-prev,b=estCorr*(-1);double bn=norm(b);
    if(norm(d)>=P.lsMinAligned&&norm(b+d)<=std::max(P.releaseAbs,std::min(P.recipTol,.35*bn))){nConfirm(d);released++;V lo=b+d;suspend(t,2);if(P.lowSpeed){leftover=lo;leftoverT=t;}reason=7;ev|=EV_RELEASE;}}
   if(P.nGate&&!nTouched&&norm(estCorr)>1e-12){V d=p-prev;if(norm(d)>=P.nAmbMin){double h=-1e9;for(unsigned k=0;k<nh;k++)if(hy[k].w>=P.nWmin)h=std::max(h,norm(hy[k].b+d+estCorr)-norm(hy[k].b+d)+hy[k].sig+P.nDrift);
    if(h>P.nHarmTol)burstAbstain=true;}}   // 1.0C.4: provisional, hypotheses unchanged (the step is judged at the next accepted callback)
   return;}
  bool posSame=norm(p-prev)<P.lsFreezeEps,velSame=norm(v)<1e-7||(norm(v)>.02&&norm(v-vel)<1e-9);
  if(P.freezeNeedsHistory){if(!posSame)jitSeen=true;if(norm(v)>1e-4&&!velSame)velSeen=true;if(!jitSeen)posSame=false;if(!velSeen)velSame=false;}
  if(posSame){freezeRun++;if(freezeRun>=P.lsFreeze)frozenT=t;}else{if(freezeRun>=P.lsFreeze)frozenT=t;freezeRun=0;}
  if(velSame){velFreezeRun++;if(velFreezeRun>=P.lsFreeze)frozenT=t;}else{if(velFreezeRun>=P.lsFreeze)frozenT=t;velFreezeRun=0;}
  posRun=(posSame&&norm(v)>.05)?posRun+1:0;   // identical positions while the controller reports motion: contradiction
  // rest jitter: real optical tracking always shows it (both real captures: at most 6 identical positions in a row), so
  // a longer identical run after jitter was seen is a frozen pose. Noiseless synthetic streams (0.8-0.9 tests) never show it.
  {V d=p-prev;double dn=norm(d),pn=norm(dPrev);   // jitter = two consecutive direction reversals of sub-2 mm steps (smooth motion never does it)
   bool rev=dn>=P.lsFreezeEps&&dn<.002&&pn>=P.lsFreezeEps&&pn<.002&&dot(d,dPrev)<-.3*dn*pn;zigRun=rev?zigRun+1:0;
   if(zigRun>=2&&++restJitN>=3)restJit=true;if(dn>=P.lsFreezeEps)dPrev=d;}
  stillRun=(norm(p-prev)<P.lsFreezeEps&&restJit&&velSeen)?stillRun+1:0;   // velSeen: the driver reports velocity (snapshot-style streams are never judged)
  zeroRun=(norm(v)<1e-7&&!(norm(p-prev)<P.lsFreezeEps)&&(velSeen||!P.freezeNeedsHistory))?zeroRun+1:0;   // exactly-zero velocity while the position jitters
  nResumeAmb=false;
  for(unsigned k=0;k<nh;k++)if(hy[k].aT<1e17&&t-hy[k].aT>P.nCommitMs){hy[k].aSum={};hy[k].aT=1e18;}   // beyond any window
  if(norm(p-prev)<P.lsFreezeEps&&jitSeen){if(!idRun){bool z=norm(vel)<1e-7&&last-nzT<=100;idT0=z?nzT:last;idP0=z?nzP:prev;idV0=z?nzV:vel;}idRun++;}   // a frozen pose may zero the velocity from its first sample
  else{
   if(P.nGate&&idRun>=P.nIdRun){   // 1.0C.4: resume after a run of identical positions: is the jump just the motion during the run?
    double T=t-idT0;V R=p-idP0-(v+idV0)*(.0005*T);double spd=std::max(norm(v),norm(idV0));
    double tol=P.gapTol0+P.gapTolSpeed*spd*T*.001+.5*norm(v-idV0)*T*.001;   // same dead-reckoning tolerance as the gap test
    if(norm(R)<=tol&&norm(p-prev)>=P.nAmbMin){nResumeAmb=true;nResumeAmbs++;}}
   idRun=0;}
  if(norm(v)>1e-7&&!(norm(p-prev)<P.lsFreezeEps)){nzT=t;nzP=p;nzV=v;}
  bool fzSig=P.freezeSuspend&&(posRun>=P.fzPos||zeroRun>=P.fzZero||(P.stillSuspend&&stillRun>=P.fzStill));
  if(!fzSig&&!fzHold&&posRun==0&&zeroRun==0&&stillRun==0){mvT=t;mvP=p;mvV=v;}   // last pose that showed no freeze pattern
  if(fzSig&&P.freezeHold&&(fzHold||(active&&!recovering))){   // 1.0C.4: hold the active correction across the frozen pose
   if(!fzHold){fzHold=true;fzT0=mvT;fzP0=mvP;fzV0=mvV;freezeGuards++;ev|=EV_GUARD;reason=21;}
   prev=p;vel=v;last=t;have=true;return;}
  if(fzHold){   // resume: offset kept vs native recovered during the frozen interval, judged like a tracking gap
   fzHold=false;double T=t-fzT0;V R=p-fzP0-(v+fzV0)*(.0005*T);double spd=std::max(norm(v),norm(fzV0));
   double tol=P.gapTol0+P.gapTolSpeed*spd*T*.001+.5*norm(v-fzV0)*T*.001;double keep=norm(R),rel=norm(R-estCorr);
   bool decisive=active&&T<=P.gapMaxMs&&tol<=.3*norm(estCorr);
   freezeRun=velFreezeRun=posRun=zeroRun=stillRun=0;
   if(decisive&&keep<=tol&&keep<rel*.35){fzKept++;reason=22;ev|=EV_GAPKEEP;clearHistory();clearAnchors();lsClear();prev=p;vel=v;last=t;have=true;remember(p,t);return;}
   if(decisive&&rel<=tol&&rel<keep*.35){fzReleased++;released++;nConfirm(R);suspend(t,2);reason=23;ev|=EV_RELEASE;prev=p;vel=v;last=t;have=true;return;}
   suspend(t,1);prev=p;vel=v;last=t;have=true;return;   // ambiguous: 0.8 guard (1.0C.3 behaviour)
  }
  if(fzSig){   // frozen pose: not tracking (0.8 guard semantics)
   uint32_t fr=freezeRun,vf=velFreezeRun,pr=posRun,zr=zeroRun,sr=stillRun;if(!(recovering&&guard==1))freezeGuards++;suspend(t,1);freezeRun=fr;velFreezeRun=vf;posRun=pr;zeroRun=zr;stillRun=sr;prev=p;vel=v;last=t;have=true;return;}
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
  if(P.nSigAdapt){double hm=holdCount?norm(v)*dt*.001*holdCount:0.;sigNow=std::sqrt(P.nSigStep*P.nSigStep+std::pow(P.nLagUnc*norm(dv),2)+hm*hm);}   // 1.0C.5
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
      double f=std::exp(-segDt/P.lagForgetMs);
      if(P.lagSegUse){lagNum=lagNum*f+dot(segR0,segDv);lagDen=lagDen*f+dd;if(lagDen>=P.lagMinExcite)lagHat=std::min(P.lagMax,std::max(P.lagMin,lagNum/lagDen));}
      else{lagSegNum=lagSegNum*f+dot(segR0,segDv);lagSegDen=lagSegDen*f+dd;if(lagSegDen>=P.lagMinExcite)lagSegHat=std::min(P.lagMax,std::max(P.lagMin,lagSegNum/lagSegDen));}
     }
     segClear();
    }
   }
  }
  if(P.lagComp&&!(P.lagSegMs>0&&P.lagSegUse)&&dt>=5&&dt<=40){   // 1.0C.1 estimator (drives the model unless lagSegUse)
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
    double keep=norm(r),rel=norm(r-estCorr);
    bool decisive=tol<=.3*norm(estCorr);
    if(decisive&&keep<=tol&&keep<rel*.35){gapKept++;reason=10;ev|=EV_GAPKEEP;handled=true;clearHistory();clearAnchors();}
    else if(decisive&&rel<=tol&&rel<keep*.35){nConfirm(r);V lo=r-estCorr;gapReleased++;released++;suspend(t,2);if(P.lowSpeed){leftover=lo;leftoverT=t;}reason=11;ev|=EV_GAPREL|EV_RELEASE;handled=true;}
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
  lastDv=dv;
  uint32_t ev0=ev;
  skipTail=false;
  if(prOn)pendingRestore(r,t,n,mode);
  if(!skipTail)stepTail(p,r,n,dt,t,speed,path,mode);
  // static-context history; callbacks taken as a discontinuity are 'explained' (n=0) so a revert can be judged
  bool explained=((ev&~ev0)&(EV_DETECT|EV_STACK|EV_ABSORB|EV_RELEASE|EV_GAPREL))!=0;
  rc[rh]={t,speed,explained?0.:n,explained?V{}:r};rh=(rh+1)%256;rcn=std::min(rcn+1,256u);
  if(!explained&&lsCtx&&n<.5*lsThr){double f=std::exp(-dt/P.lsNoiseTau);sNoise=sNoise<0?n:sNoise*f+n*(1-f);}
  // 1.0C.4: a kinematically implausible single-callback step that no rule judged: the native offset may or may not have changed
  if(P.nGate&&!nTouched&&!(recovering&&guard!=2)&&dt<=40&&speed<=2.0&&n<=.45){
   double dts=dt*.001,ab=std::max(std::max(P.nAmbMin,P.nAmbNoiseK*(sNoise<0?P.lsNoise0:sNoise)),P.nAmbK*(speed*dts+.5*P.nAmbAccel*dts*dts)+P.lrMax*norm(dv));
   if(n>=ab){
    bool jc=P.angUse&&angPend&&angStrong&&!active&&!recovering&&n>=P.jointMin&&!angIsReturn();if(jc){jointCand++;candJoint=true;}
    if(jc&&P.jointDetect){   // 1.0C.5 option: joint onset
     nConfirm(r);estCorr=r*(-1);firstJump=r;refinement={};creepSum={};contSum={};episode=t;lastCont=t;stackCount=0;active=true;
     lastJump=r;lastWindow=dt;applied++;reason=24;clearBuckets();ev|=EV_DETECT;epClean=speed<=.3;prOn=false;clearHistory();clearAnchors();jointDetects++;}
    else nAmb(r,P.nAmbP,t);}}   // kinematically implausible single-callback step (at rest or moving), unexplained
  if(released!=relSeen){relSeen=released;}
  lsJ=false;lsStep=false;lsRest=false;
 }
 // 1.0C.2 static-context discontinuity test. True: this single-callback displacement (below the 0.9 instant
 // threshold) is treated like an instant jump by detect()/activeStep() in this same callback.
 double lsThr=0,lsKin=0;bool lsCtx=false,lsStep=false,lsRest=false;uint64_t stepReleases=0,relSeen=0;
 bool lsTest(double t,double dt,double speed,double n,V r,uint32_t mode){
  lsCtx=false;lsThr=0;lsStep=false;lsRest=false;lsKin=0;
  if(!P.lowSpeed||(active&&!P.recur))return false;
  if(recovering&&guard!=2)return false;          // hard guard / arming: stream not trusted yet
  if(dt>P.lsMaxDt||speed>P.lsSpeed)return false;
  if(freezeRun>=P.lsFreeze||velFreezeRun>=P.lsFreeze||t-frozenT<=P.lsPreMs)return false;
  double span=0,maxSp=0,maxN=0;V sum{};unsigned k=0;
  for(unsigned j=0;j<rcn;j++){const auto& e=rc[(rh+255-j)%256];double age=t-e.t;if(age>P.lsPreMs)break;span=age;maxSp=std::max(maxSp,e.spd);maxN=std::max(maxN,e.n);sum=sum+e.r;k++;}
  if(k<4||span<.75*P.lsPreMs||maxSp>P.lsPreSpeed)return false;
  {double vs0=std::max(maxSp,speed),dt0=dt*.001,sn0=sNoise<0?P.lsNoise0:sNoise;lsRest=true;lsKin=std::max(P.lsNoiseK*sn0,P.lsK*(vs0*dt0+.5*P.lsAccel*dt0*dt0));}   // 1.0C.4
  if(maxN>P.lsQuiet||norm(sum)>P.lsQuiet){
   // 1.0C.3: hand still but residual history not quiet (e.g. an earlier un-acted sub-threshold step). The rule
   // cannot take an onset/stack decision here; an active correction is released instead (stepRelease).
   if(active&&!recovering){double sn=sNoise<0?P.lsNoise0:sNoise,vs=std::max(maxSp,speed),dts=dt*.001;
    double thr=std::max(std::max(P.lsMin,P.lsNoiseK*sn),P.lsK*(vs*dts+.5*P.lsAccel*dts*dts));
    double instant=mode==2?P.instantH:P.instantA;lsStep=n>=thr&&n<instant;}
   return false;}
  lsCtx=true;
  double sn=sNoise<0?P.lsNoise0:sNoise;double base=P.lsMin;
  if(active){V b=estCorr*(-1);double bn=norm(b);if(bn>0&&n>0&&std::fabs(dot(r,b))>=P.lsCos*n*bn)base=P.lsMinAligned;}
  double vs=std::max(maxSp,speed),dts=dt*.001;
  lsThr=std::max(std::max(base,P.lsNoiseK*sn),P.lsK*(vs*dts+.5*P.lsAccel*dts*dts));
  double instant=mode==2?P.instantH:P.instantA;
  return n>=lsThr&&n<instant&&n<=.45;
 }
 void pendingRestore(V r,double t,double n,uint32_t mode){
  double instant=mode==2?P.instantH:P.instantA;
  if(t-prT>P.prMs||n>=instant||(recovering&&guard!=2)){prOn=false;return;}
  prSum=prSum+r;double ps=norm(prSum),pS=norm(prS);
  if(ps>=P.prMin*pS&&dot(prSum,prS)<=-P.prCos*ps*pS&&norm(prSum+prS)<=std::max(.015,P.prMatch*pS)){
   V bnow=active?estCorr*(-1):(t-leftoverT<=P.prMs?leftover:V{});V bnew=bnow+prSum;
   if(norm(bnew)<=std::min(.45,norm(prB)+.01)){
    if(recovering){recovering=false;guard=0;}
    if(!active){active=true;episode=t;refinement={};creepSum={};contSum={};lastCont=t;stackCount=0;if(norm(firstJump)<1e-9)firstJump=prB;}
    estCorr=bnew*(-1);restores++;reason=18;ev|=EV_RESTORE;clearHistory();clearAnchors();leftover={};leftoverT=-1e18;skipTail=true;
   }
   prOn=false;
  }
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
// 1.0C.5 additions off: identical decisions to the frozen 1.0C.4.
inline void asV10C4(Params& z){z.angUse=false;z.nSigAdapt=false;z.angMimicVeto=false;z.jointDetect=false;}
inline void asV10C3(Params& z){asV10C4(z);z.nGate=false;z.freezeHold=false;z.stepRelease=true;z.nMimicSplit=false;}
inline void asV10C1(Params& z){asV10C3(z);z.lowSpeed=false;z.lagSegMs=0;z.lagSegUse=false;z.lagRobust=false;z.restOnlyRec=false;z.freezeSuspend=false;z.segWin=false;z.restoreRel=false;z.robustDetect=false;z.motionDefer=false;z.freezeNeedsHistory=false;z.burstRelease=false;z.revertRelease=false;z.stepRelease=false;z.stillSuspend=false;}
// 1.0C.3 additions off: identical decisions to 1.0C.2.
inline void asV10C2(Params& z){asV10C3(z);z.lagSegUse=true;z.lagRobust=false;z.restOnlyRec=false;z.freezeSuspend=false;z.segWin=false;z.restoreRel=false;z.robustDetect=false;z.motionDefer=false;z.freezeNeedsHistory=false;z.burstRelease=false;z.revertRelease=false;z.stepRelease=false;z.stillSuspend=false;}
inline bool setSwitch(Params& z,const std::string& k){
 if(k=="lagSegUse"){z.lagSegUse=true;return true;}if(k=="noLagRobust"){z.lagRobust=false;return true;}
 if(k=="restOnly"){z.restOnlyRec=true;return true;}if(k=="freezeSuspend"){z.freezeSuspend=true;return true;}
 if(k=="noFreezeSuspend"){z.freezeSuspend=false;return true;}if(k=="lagRobust"){z.lagRobust=true;return true;}if(k=="lagRobustAll"){z.lagRobust=true;z.lrIncreaseOnly=false;return true;}
 if(k=="segWin"){z.segWin=true;return true;}if(k=="motionDefer"){z.motionDefer=true;return true;}if(k=="noMotionDefer"){z.motionDefer=false;return true;}if(k=="noRestore"){z.restoreRel=false;return true;}if(k=="robustDetect"){z.robustDetect=true;return true;}if(k.rfind("lrMax=",0)==0){z.lrMax=std::atof(k.c_str()+6);return true;}
 if(k=="c103"){asV10C3(z);return true;}if(k=="noGate"){z.nGate=false;return true;}if(k=="noFreezeHold"){z.freezeHold=false;return true;}if(k=="stepRelease"){z.stepRelease=true;return true;}if(k=="mimicSplit"){z.nMimicSplit=true;return true;}if(k=="noEpochKeep"){z.nEpochKeep=false;return true;}if(k=="epochKeep"){z.nEpochKeep=true;return true;}if(k=="sigDraft"){z.nSigMoment=false;z.nSigQuadStep=false;return true;}if(k=="sigLinearStep"){z.nSigQuadStep=false;return true;}
 if(k.rfind("nAmbP=",0)==0){z.nAmbP=std::atof(k.c_str()+6);return true;}if(k.rfind("nHarmTol=",0)==0){z.nHarmTol=std::atof(k.c_str()+9);return true;}
 if(k=="c104"){asV10C4(z);return true;}if(k=="noAng"){z.angUse=false;return true;}if(k=="noSigAdapt"){z.nSigAdapt=false;return true;}if(k=="mimicVeto"){z.angMimicVeto=true;return true;}if(k=="jointDetect"){z.jointDetect=true;return true;}if(k=="noAngRet"){z.angReturnLik=false;return true;}
 if(k=="noBurstRel"){z.burstRelease=false;return true;}if(k=="noRevertRel"){z.revertRelease=false;return true;}if(k=="noStepRel"){z.stepRelease=false;return true;}if(k=="noStill"){z.stillSuspend=false;return true;}
 return false;}
// Every 1.0C.1 addition off (with the 1.0C ones switched off by the caller): reproduces 0.9 exactly.
inline void compatOff(Params& z){z.minDtMs=0;z.lagComp=false;z.velHold=false;z.confirmRec=0;z.recWinMs=0;z.releaseRel=0;z.freshBelow=0;}

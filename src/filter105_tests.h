#pragma once
// 1.0C.5 tests (portable: Linux check and Windows test.exe). Global Filter = 1.0C.5 (filter10c5.h).
#include <random>
#include <vector>
namespace c104ref {
#include "frozen_v10C4_filter10c4.h"
}
namespace f105test{
inline Q qmulT(Q a,Q b){return qmul(a,b);}
inline int run(void(*req)(bool,const char*)){
 int n=0;auto R=[&](bool x,const char* m){req(x,m);n++;};
 auto un=[](){Filter f;f.P.armGate=false;return f;};
 std::mt19937 g(105);std::uniform_real_distribution<double> u(0,1);std::normal_distribution<double> nz(0,.00003),vn(0,.002);
 { // asV10C4(): bit-identical to the frozen 1.0C.4, with and without orientation input
   std::mt19937 r(9);std::uniform_real_distribution<double> U(-1,1),P(0,1);bool same=true;
   for(int k=0;k<60&&same;k++){Filter a;asV10C4(a.P);c104ref::Filter b;double t=1000;V x{0,1,0},bias{},v{};int frz=0;V fp{};Q q{};
    for(int i=0;i<3000;i++){if(P(r)<.004)bias=bias+V{U(r),U(r),U(r)}*.06;if(P(r)<.003)bias={};if(P(r)<.01)v=V{U(r),U(r),U(r)}*(P(r)<.5?.05:1.2);
     if(!frz&&P(r)<.002){frz=(int)(20+P(r)*100);fp=x+bias;}
     x=x+v*.0034;V p=frz?fp:x+bias+V{U(r),U(r),U(r)}*.0003;if(frz)frz--;double dt=P(r)<.2?.06:P(r)<.01?80:3.4;t+=dt;bool valid=P(r)>.001;
     V w{U(r)*3,U(r)*3,U(r)*3};q=qmul(q,qexpv(w*(dt*.001)));if(P(r)<.003)q=qmul(qexpv(V{U(r),U(r),U(r)}*.3),q);
     if(valid){if(k%2)a.stepPose(p,v,t,1,q,w,true);else a.step(p,v,t,1);b.step({p.x,p.y,p.z},{v.x,v.y,v.z},t,1);}else{a.suspend(t,1);b.suspend(t,1);}
     if(std::fabs(a.correction.x-b.correction.x)+std::fabs(a.correction.y-b.correction.y)+std::fabs(a.correction.z-b.correction.z)>1e-12){same=false;break;}}}
   R(same,"asV10C4(): bit-identical corrections to the frozen 1.0C.4 (60 random streams x 3000 callbacks, half with orientation input)");}
 V x{.4,.9,-.9};
 // a still hand with orientation: quaternion updated every other callback (as the real stream), angular velocity w
 auto restQ=[&](Filter& f,V p0,double& t,int k,Q& q,V w){for(int i=0;i<k;i++){double dt=3.4;q=qmul(q,qexpv(w*(dt*.001)));V p=p0+V{nz(g),nz(g),nz(g)};f.ev=0;
   static Q shown{};if(i%2==0)shown=q;f.stepPose(p,{vn(g),vn(g),vn(g)},t,1,shown,w,true);t+=dt;}};
 { // orientation cue: consistent rotation never strong; a 10 deg jump is strong; exactly-zero angular velocity -> no cue; invalid / sign flip
   Filter f=un();double t=1000;Q q{};V w{.4,.1,-.2};restQ(f,x,t,2000,q,w);
   R(f.angSamples>500&&f.angStrongN==0,"steady rotation with bursty quaternion updates: no strong orientation cue");
   Q j=qmul(qexpv(V{0,.1745,0}),q);f.stepPose(x,{},t,1,j,w,true);t+=3.4;R(f.angStrong&&f.angInn>8&&f.rotOnly==1&&(f.ev&EV_ANG),"10 deg orientation jump: strong cue, rotation-only tracking event (no position step)");
   Filter z=un();double tz=1000;Q qz{};restQ(z,x,tz,300,qz,w);uint64_t s0=z.angSamples;for(int i=0;i<40;i++){qz=qmul(qz,qexpv(w*.0034));z.stepPose(x,{},tz,1,qz,V{},true);tz+=3.4;}
   R(z.angSamples<=s0+15&&z.angStrongN==0,"exactly-zero angular velocity (dropout): cue held <= 50 ms, then no cue");
   Filter iq=un();double ti=1000;Q qi{};restQ(iq,x,ti,300,qi,w);iq.stepPose(x,{},ti,1,Q{0,0,0,0},w,true);ti+=3.4;iq.stepPose(x,{},ti,1,Q{-qi.w,-qi.x,-qi.y,-qi.z},w,true);ti+=3.4;
   for(int i=0;i<20;i++){qi=qmul(qi,qexpv(w*.0034));Q s=i%2?qi:Q{-qi.w,-qi.x,-qi.y,-qi.z};iq.stepPose(x,{},ti,1,s,w,true);ti+=3.4;}
   R(iq.angInvalidN==1&&iq.angStrongN==0&&iq.correction.x==0,"invalid quaternion counted, quaternion sign flips are no rotation");}
 { // L-type: a stale ambiguous hypothesis of the opposite direction blocks the 1.0C.4 correction; an onset whose
   // orientation jumps (5 deg) cannot be the full-pose return of that stale, orientation-free offset -> 1.0C.5 corrects
   V J{-.044,-.092,-.027};   // the real L180929 jump (105 mm)
   auto scenario=[&](bool withRot,bool staleRot,bool ang,double& applied,unsigned& nh){
    Filter f=un();if(!ang)f.P.angUse=false;double t=1000;Q q{};V w{.3,.2,.1};restQ(f,x,t,800,q,w);
    f.nh=2;f.hy[0]=Filter::Hyp{};f.hy[0].w=.5;f.hy[0].sig=.003;f.hy[1]=Filter::Hyp{};f.hy[1].b=J*(-1);f.hy[1].w=.5;f.hy[1].sig=.0042;   // stale split: earlier step of -J taken as tracking (50 %)
    if(staleRot)f.hy[1].ro=V{-1.25,4.94,-.53};   // ... with its own orientation offset (then the jump below is its exact return)
    q=qmul(q,qexpv(w*.0034));Q qs=withRot?qmul(qexpv(V{.0218,-.0862,.0093}),q):q;f.stepPose(x+J,{},t,1,qs,w,true);t+=3.4;restQ(f,x+J,t,50,qs,w);
    applied=norm(f.correction);nh=f.nh;};
   double a4,a5,a5n,a5r;unsigned h4,h5,h5n,h5r;scenario(true,false,false,a4,h4);scenario(true,false,true,a5,h5);scenario(false,false,true,a5n,h5n);scenario(true,true,true,a5r,h5r);
   R(a4<1e-9,"stale opposite hypothesis: 1.0C.4 behaviour abstains on the 105 mm onset (the real L180929 outcome)");
   R(std::fabs(a5-norm(J))<.003&&h5==1,"1.0C.5: onset with a 5 deg orientation jump is not that offset's full-pose return: stale hypothesis dropped, corrected");
   R(a5n<1e-9,"1.0C.5 without orientation jump: still ambiguous, abstains (as 1.0C.4)");
   R(a5r<1e-9,"1.0C.5 when the jump exactly undoes the stale offset's orientation (consistent return): abstains");}
 { // rotation return after an onset with orientation jump; the later position return stays consistent
   Filter f=un();double t=1000;Q q{};V w{.2,.1,.1};restQ(f,x,t,800,q,w);V J{0,.12,0};V rj{.15,0,0};
   q=qmul(q,qexpv(w*.0034));Q qa=qmul(qexpv(rj),q);f.stepPose(x+J,{},t,1,qa,w,true);t+=3.4;restQ(f,x+J,t,300,qa,w);
   R(norm(f.correction+J)<.003&&norm(f.hy[0].ro)>7,"onset with an 8.6 deg orientation jump: corrected, orientation offset kept with the hypothesis");
   qa=qmul(qa,qexpv(w*.0034));Q qb=qmul(qexpv(rj*(-1)),qa);f.stepPose(x+J,{},t,1,qb,w,true);t+=3.4;restQ(f,x+J,t,300,qb,w);
   R(f.rotReturns==1&&norm(f.correction+J)<.003&&norm(f.hy[0].ro)<2,"orientation returns first (inverse jump): counted, the position correction stays");
   f.ev=0;qb=qmul(qb,qexpv(w*.0034));f.stepPose(x,{},t,1,qb,w,true);t+=3.4;
   R(norm(f.correction)<1e-9&&f.angInconsistent==0,"then the position returns: released, consistent full-pose return");}
 { // adaptive step uncertainty: a step judged under a large velocity change carries more uncertainty
   Filter a=un(),b=un();b.P.nSigAdapt=false;double ta=1000,tb=1000;Q q{};V w{};restQ(a,x,ta,600,q,w);Q q2{};restQ(b,x,tb,600,q2,w);
   V J{.09,0,0};a.stepPose(x+J,{.8,0,0},ta,1,q,w,true);b.stepPose(x+J,{.8,0,0},tb,1,q2,w,true);
   R(a.nh>=1&&b.nh>=1&&a.nSigMax()>b.nSigMax()+.02,"step judged under a 0.8 m/s velocity change: sigma grows with lrMax x |dv|");}
 { // options: MIMIC veto keeps the correction while the fault's orientation offset persists; joint detection
   auto mimic=[&](bool veto,double& keep){Filter f=un();f.P.angMimicVeto=veto;double t=1000;Q q{};V w{.2,.1,.1};restQ(f,x,t,800,q,w);V J{0,.12,0};
    q=qmul(q,qexpv(w*.0034));Q qa=qmul(qexpv(V{0,0,.2}),q);f.stepPose(x+J,{},t,1,qa,w,true);t+=3.4;restQ(f,x+J,t,300,qa,w);
    // physical reach back along -J at 0.4 m/s whose velocity lags 40 ms (the residual looks like a gradual native return)
    V p=x+J;V vel{};for(int i=0;i<120;i++){V vt=i<88?V{0,-.4,0}:V{};vel=vel+(vt-vel)*(3.4/40.);p=p+vt*.0034;qa=qmul(qa,qexpv(w*.0034));f.stepPose(p,vel,t,1,qa,w,true);t+=3.4;}
    restQ(f,p,t,300,qa,w);keep=norm(f.correction);};
   double k0,k1;mimic(false,k0);mimic(true,k1);
   R(k1>=k0-1e-9,"option angMimicVeto: never releases more than without it on a lagging reach while the orientation offset persists");
   Filter jd=un();jd.P.jointDetect=true;double t=1000;Q q{};V w{.3,0,0};
   for(int i=0;i<400;i++){V p=x+V{.0016*i,0,0};q=qmul(q,qexpv(w*.0034));jd.stepPose(p,{.47,0,0},t,1,q,w,true);t+=3.4;}
   V p=x+V{.0016*400,0,0}+V{0,.04,0};q=qmul(qexpv(V{0,.15,0}),qmul(q,qexpv(w*.0034)));jd.stepPose(p,{.47,0,0},t,1,q,w,true);
   R(jd.jointDetects==1&&norm(jd.estCorr+V{0,.04,0})<.003,"option jointDetect: a 4 cm implausible step with a strong orientation jump while moving starts a correction");
   { Filter of=un();double t2=1000;Q q2{};for(int i=0;i<400;i++){V p2=x+V{.0016*i,0,0};q2=qmul(q2,qexpv(w*.0034));of.stepPose(p2,{.47,0,0},t2,1,q2,w,true);t2+=3.4;}
     V p2=x+V{.0016*400,0,0}+V{0,.04,0};q2=qmul(qexpv(V{0,.15,0}),qmul(q2,qexpv(w*.0034)));of.stepPose(p2,{.47,0,0},t2,1,q2,w,true);
     R(of.jointCand==1&&of.candJoint&&of.jointDetects==0&&norm(of.correction)<1e-12&&norm(of.estCorr)<1e-12,"jointDetect OFF (default): the candidate is counted for shadow review, nothing is corrected");}
   { double kk;Filter f=un();double t3=1000;Q q3{};V w3{.2,.1,.1};restQ(f,x,t3,800,q3,w3);V J{0,.12,0};
     q3=qmul(q3,qexpv(w3*.0034));Q qa=qmul(qexpv(V{0,0,.2}),q3);f.stepPose(x+J,{},t3,1,qa,w3,true);t3+=3.4;restQ(f,x+J,t3,300,qa,w3);
     V p3=x+J;V vel{};for(int i=0;i<120;i++){V vt=i<88?V{0,-.4,0}:V{};vel=vel+(vt-vel)*(3.4/40.);p3=p3+vt*.0034;qa=qmul(qa,qexpv(w3*.0034));f.stepPose(p3,vel,t3,1,qa,w3,true);t3+=3.4;}
     kk=norm(f.correction);R(f.mimicVetoes==0&&std::fabs(kk-k0)<1e-12,"angMimicVeto OFF (default): identical result to the reference run (candidates are only counted)");
     (void)f.mimicCand;}}
 { // decision snapshot for the logs
   Filter f=un();double t=1000;Q q{};restQ(f,x,t,300,q,V{});f.nh=2;f.hy[0].w=.7;f.hy[1]=Filter::Hyp{};f.hy[1].w=.3;f.hy[1].b={.01,0,0};f.hy[1].ro={3,0,0};
   Filter::NSnap s;f.snap(s);R(s.nh==2&&std::fabs(s.w[0]+s.w[1]-1)<1e-6&&s.w[2]==0&&std::fabs(norm(s.ro[1])-3)<1e-9,"decision snapshot: weights, offsets and orientation state of the hypotheses");}
 { // long session with orientation: bounded state, finite, <= 4 hypotheses
   std::mt19937 r(12);std::uniform_real_distribution<double> U(-1,1),P(0,1);Filter a=un();double t=1000;V xa{0,1,0},bias{},v{};Q q{};bool ok=true;
   for(int i=0;i<200000;i++){if(P(r)<.002)bias=bias+V{U(r),U(r),U(r)}*.05;if(P(r)<.001)bias={};if(P(r)<.005)v=V{U(r),U(r),U(r)}*(P(r)<.7?.02:1.0);
    V w{U(r)*4,U(r)*4,U(r)*4};double dt=P(r)<.2?.06:3.4;q=qmul(q,qexpv(w*(dt*.001)));if(P(r)<.0005)q=qmul(qexpv(V{U(r),U(r),U(r)}*.3),q);
    xa=xa+v*.0034;t+=dt;Q qs=P(r)<.001?Q{0,0,0,0}:P(r)<.01?Q{-q.w,-q.x,-q.y,-q.z}:q;a.stepPose(xa+bias+V{U(r),U(r),U(r)}*.0003,v,t,1,qs,P(r)<.01?V{}:w,true);
    if(!finite(a.correction)||norm(a.correction)>.45+1e-9||a.nh>4||a.nh<1||!std::isfinite(a.angZq99))ok=false;
    double sw=0;for(unsigned k=0;k<a.nh;k++){sw+=a.hy[k].w;if(!finite(a.hy[k].ro))ok=false;}if(std::fabs(sw-1)>1e-6)ok=false;}
   R(ok,"200k-callback session with orientation noise, sign flips, invalid quaternions and angular-velocity dropouts: bounded, finite");
   R(sizeof(Filter)<=32768,"sizeof(Filter) <= 32 KiB");}
 return n;
}
}

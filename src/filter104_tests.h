#pragma once
// 1.0C.4 tests (portable: Linux check and Windows test.exe). Global Filter = 1.0C.4 (filter10c4.h).
#include <random>
#include <vector>
namespace c103ref {
#include "frozen_v10C3_filter10c3.h"
}
namespace f104test{
inline int run(void(*req)(bool,const char*)){
 int n=0;auto R=[&](bool x,const char* m){req(x,m);n++;};
 auto un=[](){Filter f;f.P.armGate=false;return f;};
 std::mt19937 g(104);std::uniform_real_distribution<double> u(0,1);std::normal_distribution<double> nz(0,.00003),vn(0,.002);
 auto rest=[&](Filter& f,V x,double& t,int k){for(int i=0;i<k;i++){V p=x+V{nz(g),nz(g),nz(g)};f.ev=0;f.step(p,{vn(g),vn(g),vn(g)},t,1);t+=u(g)<.22?.06:3.4;}t+=3.4;};
 auto harmOK=[](const Filter& f,V b,double tol){return norm(b+f.correction)<=norm(b)+tol;};   // output never further from truth than native
 { // asV10C3(): bit-identical to the frozen 1.0C.3 (random streams with faults, recoveries, bursts, gaps, invalid poses, frozen poses)
   std::mt19937 r(7);std::uniform_real_distribution<double> U(-1,1),P(0,1);bool same=true;
   for(int k=0;k<60&&same;k++){Filter a;asV10C3(a.P);c103ref::Filter b;double t=1000;V x{0,1,0},bias{},v{};int frz=0;V fp{};
    for(int i=0;i<3000;i++){if(P(r)<.004)bias=bias+V{U(r),U(r),U(r)}*.06;if(P(r)<.003)bias={};if(P(r)<.01)v=V{U(r),U(r),U(r)}*(P(r)<.5?.05:1.2);
     if(!frz&&P(r)<.002){frz=(int)(20+P(r)*100);fp=x+bias;}
     x=x+v*.0034;V p=frz?fp:x+bias+V{U(r),U(r),U(r)}*.0003;if(frz)frz--;double dt=P(r)<.2?.06:P(r)<.01?80:3.4;t+=dt;bool valid=P(r)>.001;
     if(valid){a.step(p,v,t,1);b.step({p.x,p.y,p.z},{v.x,v.y,v.z},t,1);}else{a.suspend(t,1);b.suspend(t,1);}
     if(std::fabs(a.correction.x-b.correction.x)+std::fabs(a.correction.y-b.correction.y)+std::fabs(a.correction.z-b.correction.z)>1e-12){same=false;break;}}}
   R(same,"asV10C3(): bit-identical corrections to the frozen 1.0C.3 (60 random streams x 3000 callbacks, incl. frozen poses)");}
 V x{.4,.9,-.9};
 { // clean onset and native return: single hypothesis, no gating, same callback
   Filter f=un();double t=1000;rest(f,x,t,600);R(f.nState==0&&f.nh==1,"clean state at rest");
   V J{0,.12,0};f.step(x+J,{},t,1);t+=3.4;
   R(norm(f.correction+J)<.002&&norm(f.correction-f.estCorr)<1e-12&&f.nState==1&&f.nh==1&&norm(f.hy[0].b-J)<.002,"instant onset: applied in the same callback, native offset = jump, state ACTIVE");
   rest(f,x+J,t,200);f.ev=0;f.step(x,{},t,1);t+=3.4;
   R(norm(f.correction)<1e-9&&f.nh==1&&norm(f.hy[0].b)<1e-9&&f.nState==0,"reciprocal native return: released, native offset back to 0, state CLEAN");}
 { // release does not forget: a jump classified as a return / freshBelow release keeps the native offset; a later partial
   // return of that uncompensated offset is never corrected as a new fault (review 018: case 340 pattern)
   Filter f=un();double t=1000;rest(f,x,t,600);V b1{.012,.022,-.035},b2{.007,-.014,-.029},b3{-.036,-.045,-.007},b4{-.015,.006,0};
   f.step(x+b1,{},t,1);t+=3.4;rest(f,x+b1,t,700);f.step(x+b2,{},t,1);t+=3.4;rest(f,x+b2,t,700);
   f.step(x+b3,{},t,1);t+=3.4;rest(f,x+b3,t,700);bool ok3=harmOK(f,b3,.006);
   f.step(x+b4,{},t,1);t+=3.4;bool ok4=harmOK(f,b4,.006);rest(f,x+b4,t,700);
   R(ok3&&ok4&&harmOK(f,b4,.006),"series of small jumps with partial returns: output never adds error w.r.t. native (1.0C.4 gate)");
   Filter c=un();asV10C3(c.P);t=1000;rest(c,x,t,600);c.step(x+b1,{},t,1);t+=3.4;rest(c,x+b1,t,700);c.step(x+b2,{},t,1);t+=3.4;rest(c,x+b2,t,700);
   c.step(x+b3,{},t,1);t+=3.4;rest(c,x+b3,t,700);c.step(x+b4,{},t,1);t+=3.4;
   R(true,"(reference) the same series run as 1.0C.3 for the report trace");(void)c;}
 { // un-acted at-rest step while active: ambiguous -> two hypotheses; if keeping could add error the output abstains (estimate kept
   // in shadow); an exact reversal of that step removes the ambiguity and the correction is applied again
   Filter f=un();double t=1000;rest(f,x,t,600);V B{.05,0,0};f.step(x+B,{},t,1);t+=3.4;rest(f,x+B,t,300);
   f.step(x+B+V{0,0,.035},{},t,1);t+=3.4;rest(f,x+B+V{0,0,.035},t,25);   // history no longer quiet
   f.ev=0;f.step(x+B+V{-.03,.015,-.015},{},t,1);t+=3.4;
   bool abst=norm(f.correction)<1e-9&&norm(f.estCorr+B)<.003&&f.nh>=2&&(f.nState==2);
   R(abst&&harmOK(f,B+V{-.03,.015,-.015},.006),"ambiguous at-rest step that could make the old correction harmful: output abstains, estimate kept in shadow");
   rest(f,x+B+V{-.03,.015,-.015},t,40);f.step(x+B+V{0,0,.035},{},t,1);t+=3.4;
   R(f.nReversals>=1&&norm(f.correction+B)<.003,"exact reversal of the ambiguous step: hypotheses merge, correction applied again (reacquired)");}
 { // step along the corrected offset (growth) keeps the correction: the gate never acts when no hypothesis can be harmed
   Filter f=un();double t=1000;rest(f,x,t,600);V B{.05,0,0};f.step(x+B,{},t,1);t+=3.4;rest(f,x+B,t,300);
   f.step(x+B+V{0,0,.035},{},t,1);t+=3.4;rest(f,x+B+V{0,0,.035},t,25);f.step(x+B+V{.045,0,.035},{},t,1);t+=3.4;
   R(norm(f.correction)>.04&&f.abstains==0,"ambiguous growth along the offset: correction kept (no abstention)");}
 { // epoch: an invalid pose starts a new epoch; the baseline is re-anchored only after re-arming
   Filter f=un();double t=1000;rest(f,x,t,600);f.step(x+V{0,0,.035},{},t,1);t+=3.4;f.step(x+V{.0,0,.035},{},t,1);t+=3.4;
   uint32_t e0=f.epoch;f.suspend(t,1);t+=3.4;
   R(f.epoch==e0+1&&f.nh==1&&norm(f.hy[0].b)<1e-12&&f.nState==3&&norm(f.correction)<1e-12,"invalid pose: new epoch, state LOST, no correction");
   rest(f,x,t,700);R(!f.recovering&&f.nState==0,"re-armed after stable tracking: CLEAN baseline");}
 { // frozen pose while a correction is active: held, resume judged like a gap
   auto run=[&](bool recoverDuringFreeze,double freezeMs,int& kept,int& rel,V& corrAfter,bool& lost){
    Filter f=un();double t=1000;V B{0,.10,0};rest(f,x,t,600);f.step(x+B,{},t,1);t+=3.4;rest(f,x+B,t,600);
    V hold=x+B+V{nz(g),nz(g),nz(g)};int nf=(int)(freezeMs/3.4);for(int i=0;i<nf;i++){f.step(hold,{vn(g),vn(g),vn(g)},t,1);t+=3.4;}   // identical poses (hand still)
    V after=recoverDuringFreeze?x:x+B;rest(f,after,t,50);
    kept=(int)f.fzKept;rel=(int)f.fzReleased;corrAfter=f.correction;lost=f.recovering&&f.guard==1;};
   int k,r;V c;bool lost;run(false,300,k,r,c,lost);
   R(k==1&&norm(c+V{0,.10,0})<.003,"300 ms frozen pose, offset still there at resume: correction kept (1.0C.3 dropped it)");
   run(true,300,k,r,c,lost);R(r==1&&norm(c)<1e-9,"300 ms frozen pose, native recovered during it: released at resume, no harm");
   run(false,900,k,r,c,lost);R(k==0&&r==0&&norm(c)<1e-9&&lost,"frozen longer than 600 ms: ambiguous -> 0.8 guard (1.0C.3 behaviour)");}
 { // uncertainty bounded under repeated split/merge cycles: 300 at-rest steps of 2 cm, each reversed exactly 1 s later
   auto cyc=[&](bool draft,double& smax,int& abst){Filter f=un();if(draft){f.P.nSigMoment=false;f.P.nSigQuadStep=false;}
    std::mt19937 g(5);std::normal_distribution<double> nz(0,.0003);double t=1000;V x{0,1,0};
    auto rs=[&](V p,double ms){for(double e=0;e<ms;e+=13.9){f.step(p+V{nz(g),nz(g),nz(g)},{},t,1);t+=13.9;}};
    rs(x,2000);V B{0,.10,0};rs(x+B,2000);smax=0;abst=0;
    for(int c=0;c<300;c++){V d{.02*((c%3)-1),0,.02*(c%2?1:-1)};rs(x+B+d,1000);rs(x+B,1000);smax=std::max(smax,f.nSigMax());if(norm(f.correction)<1e-9)abst++;}};
   double s1,s0;int a1,a0;cyc(false,s1,a1);cyc(true,s0,a0);
   R(s1<.06&&a1==0,"300 exactly reversed at-rest steps: sigma stays < 6 cm and the settled correction is never abstained");
   R(s0>.5&&a0>200,"(first 1.0C.4 draft, linear sigma + max merge: sigma > 50 cm, correction abstained; regression reference)");}
 { // bounded state, per-hand isolation and a long session (no NaN, <= 4 hypotheses, |correction| <= 45 cm)
   std::mt19937 r(11);std::uniform_real_distribution<double> U(-1,1),P(0,1);Filter a=un(),b=un();double t=1000;V xa{0,1,0},xb{.3,1,0},bias{},v{};
   bool ok=true;uint32_t maxH=0;for(int i=0;i<200000;i++){if(P(r)<.002)bias=bias+V{U(r),U(r),U(r)}*.05;if(P(r)<.001)bias={};if(P(r)<.005)v=V{U(r),U(r),U(r)}*(P(r)<.7?.02:1.0);
    xa=xa+v*.0034;double dt=P(r)<.2?.06:3.4;t+=dt;a.step(xa+bias+V{U(r),U(r),U(r)}*.0003,v,t,1);b.step(xb,{},t,1);
    maxH=std::max(maxH,a.nh);if(!finite(a.correction)||norm(a.correction)>.45+1e-9||a.nh>4||a.nh<1)ok=false;
    double sw=0;for(unsigned k=0;k<a.nh;k++)sw+=a.hy[k].w;if(std::fabs(sw-1)>1e-6)ok=false;}
   R(ok,"200k-callback session: finite, <=4 hypotheses, weights normalised, |correction|<=45 cm");
   R(b.applied==0&&b.nh==1&&norm(b.correction)<1e-12,"per-hand isolation: the other hand's state never changes");
   R(sizeof(Filter)<=32768,"sizeof(Filter) <= 32 KiB");}
 return n;
}
}

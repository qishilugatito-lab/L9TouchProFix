#pragma once
// 1.0C.2 estimator tests (portable: Linux check and Windows test.exe). Global Filter = 1.0C.2 (filter10c2.h).
#include <random>
#include <vector>
namespace c101ref {
#include "frozen_v10C1_filter10c1.h"
}
namespace f102test{
inline int run(void(*req)(bool,const char*)){
 int n=0;auto R=[&](bool x,const char* m){req(x,m);n++;};
 auto un=[](){Filter f;f.P.armGate=false;return f;};
 // real-capture-like cadence: 3.4 ms with 22 % bursts (0.06 ms), tiny velocity noise, hand still
 std::mt19937 g(11);std::uniform_real_distribution<double> u(0,1);std::normal_distribution<double> nz(0,.00003),vn(0,.002);
 auto rest=[&](Filter& f,V x,double& t,int k){for(int i=0;i<k;i++){V p=x+V{nz(g),nz(g),nz(g)};f.ev=0;f.step(p,{vn(g),vn(g),vn(g)},t,1);t+=u(g)<.22?.06:3.4;}t+=3.4;};   // ends >=3.4 ms after the last pose
 { Filter f=un();double t=1000;V x{.4,.9,-.9};rest(f,x,t,600);
   f.ev=0;f.step(x+V{0,-.044,-.05},{vn(g),vn(g),vn(g)},t,1);
   R(norm(f.correction-V{0,.044,.05})<.002&&(f.ev&EV_LOWSPEED)&&(f.ev&EV_DETECT),"still hand: 6.7 cm single-callback jump corrected in the same callback (static-context rule)");
   t+=3.4;rest(f,x+V{0,-.044,-.05},t,300);R(norm(f.correction-V{0,.044,.05})<.003,"static-context correction kept while the hand stays still");}
 { Filter f=un();double t=1000;V x{.4,.9,-.9};for(int i=0;i<600;i++){x=x+V{.3*.0034,0,0};f.step(x,{.3,0,0},t,1);t+=3.4;}
   f.step(x+V{0,.05,0},{.3,0,0},t,1);R(norm(f.correction)<1e-9,"moving hand (0.3 m/s): 5 cm jump below the 0.9 threshold is not corrected (1.0C.1 behaviour)");}
 { // recurrence after a partial recovery (shape of real L capture a historical session: 11.9 cm, -5.1 cm, +6.7 cm, hand still)
   Filter f=un();double t=1000;V x{.4,.9,-.9};rest(f,x,t,600);V d1{-.0406,-.0858,-.0725},d2{.0097,.0422,.0261},d3{-.0002,-.0444,-.0496};
   f.step(x+d1,{},t,1);t+=3.4;rest(f,x+d1,t,800);R(norm(f.correction+d1)<.002,"first jump (11.9 cm) corrected");
   f.ev=0;f.step(x+d1+d2,{},t,1);t+=3.4;R((f.ev&EV_ABSORB)&&norm(f.correction+d1+d2)<.003,"abrupt partial native recovery absorbed in the same callback");
   rest(f,x+d1+d2,t,1500);f.ev=0;f.step(x+d1+d2+d3,{},t,1);t+=3.4;
   R((f.ev&EV_STACK)&&(f.ev&EV_LOWSPEED)&&norm(f.correction+d1+d2+d3)<.004,"recurrence (6.7 cm, along the first fault) stacked in the same callback");
   rest(f,x+d1+d2+d3,t,600);f.ev=0;f.step(x,{},t,1);R((f.ev&EV_RELEASE)&&norm(f.correction)<1e-9,"full native recovery afterwards: released");}
 { Filter f=un();double t=1000;V x{.4,.9,-.9};rest(f,x,t,600);for(int i=0;i<20;i++){f.step(x,{},t,1);t+=3.4;}
   f.step(x+V{.05,0,0},{},t,1);R(norm(f.correction)<1e-9,"frozen pose (20 identical positions): resume jump is not evidence");}
 { Filter f=un();double t=1000;V x{.4,.9,-.9};rest(f,x,t,600);for(int i=0;i<20;i++){f.step(x+V{nz(g),nz(g),nz(g)},{0,0,0},t,1);t+=3.4;}
   f.step(x+V{.05,0,0},{},t,1);R(norm(f.correction)<1e-9,"exactly-zero reported velocity run (frozen velocity): resume jump is not evidence");}
 { Filter f=un();double t=1000;V x{.4,.9,-.9};rest(f,x,t,600);t+=19;f.step(x+V{.045,0,0},{},t,1);
   R(norm(f.correction)<1e-9,"19 ms callback gap: 4.5 cm is within the kinematic bound, not corrected");}
 { Filter f=un();double t=1000;V x{.4,.9,-.9};rest(f,x,t,600);f.step(x+V{.04,.01,0},{},t,1);t+=3.4;bool on=norm(f.correction)>.03;
   f.ev=0;f.step(x,{},t,1);t+=3.4;rest(f,x,t,300);R(on&&norm(f.correction)<1e-9,"transient 4 cm spike: corrected while present, released when it reverts (no residual offset)");}
 { // released episode with a leftover: its later native return (sub-threshold, hand still) is not a new fault
   Filter f=un();double t=1000;V x{.4,.9,-.9};rest(f,x,t,600);V d{.12,0,0},back{-.0755,0,0};
   f.step(x+d,{},t,1);t+=3.4;rest(f,x+d,t,800);f.ev=0;f.step(x+d+back,{},t,1);t+=3.4;R((f.ev&EV_RELEASE)&&norm(f.correction)<1e-9,"7.55 cm reverse jump releases (0.9 reciprocal rule), 4.45 cm leftover remembered");
   rest(f,x+d+back,t,900);f.ev=0;f.step(x,{},t,1);R(norm(f.correction)<1e-9&&(f.ev&EV_RETURN),"native return of the 4.45 cm leftover (hand still) is not corrected as a new fault");}
 { // lag estimate at high cadence (segment regression); 1.0C.1 needs dt >= 5 ms per callback and stays unexcited
   Filter f=un();c101ref::Filter o;o.P.armGate=false;double t=1000;V x{0,1,0};std::vector<V> vh;
   for(int i=0;i<12000;i++){double s=std::sin(i*.02),c=std::cos(i*.02);V v{1.5*c,0,.6*s};x=x+v*.0034;vh.push_back(v);V rep=vh.size()>3?vh[vh.size()-4]:V{};
    f.step(x,rep,t,1);o.step({x.x,x.y,x.z},{rep.x,rep.y,rep.z},t,1);t+=3.4;}
   double Ls=f.P.lagSegUse?f.lagHat:f.lagSegHat;   // 1.0C.3: the segment estimate is telemetry (lagSegHat) unless lagSegUse
   R(Ls>.007&&Ls<.017&&f.applied==0,"288 Hz: velocity latency (~10 ms) estimated on >=8 ms segments, no false correction");
   R(o.lagDen<o.P.lagMinExcite,"frozen 1.0C.1 lag estimator not excited at 288 Hz (reason for the change)");}
 { // asV10C1(): identical decisions to the frozen 1.0C.1 on mixed random streams (faults, recoveries, bursts, gaps)
   std::mt19937 r(3);std::uniform_real_distribution<double> U(-1,1),P(0,1);bool same=true;
   for(int k=0;k<60&&same;k++){Filter a;asV10C1(a.P);c101ref::Filter b;double t=1000;V x{0,1,0},bias{};V v{};
    for(int i=0;i<3000;i++){if(P(r)<.004)bias=bias+V{U(r),U(r),U(r)}*.06;if(P(r)<.003)bias={};if(P(r)<.01)v=V{U(r),U(r),U(r)}*(P(r)<.5?.05:1.2);
     x=x+v*.0034;V p=x+bias+V{U(r),U(r),U(r)}*.0003;double dt=P(r)<.2?.06:P(r)<.01?80:3.4;t+=dt;bool valid=P(r)>.001;
     if(valid){a.step(p,v,t,1);b.step({p.x,p.y,p.z},{v.x,v.y,v.z},t,1);}else{a.suspend(t,1);b.suspend(t,1);}
     if(std::fabs(a.correction.x-b.correction.x)+std::fabs(a.correction.y-b.correction.y)+std::fabs(a.correction.z-b.correction.z)>1e-12){same=false;break;}}}
   R(same,"asV10C1(): bit-identical corrections to the frozen 1.0C.1 (60 random streams x 3000 callbacks)");}
 return n;
}
}

#pragma once
// 1.0C.3 estimator tests (portable: Linux check and Windows test.exe). Global Filter = 1.0C.4 (filter10c4.h); tests that
// assert a 1.0C.3-only behaviour changed by 1.0C.4 run with asV10C3().
#include <random>
#include <vector>
namespace c102ref {
#include "frozen_v10C2_filter10c2.h"
}
namespace f103test{
inline int run(void(*req)(bool,const char*)){
 int n=0;auto R=[&](bool x,const char* m){req(x,m);n++;};
 auto un=[](){Filter f;f.P.armGate=false;return f;};
 std::mt19937 g(21);std::uniform_real_distribution<double> u(0,1);std::normal_distribution<double> nz(0,.00003),vn(0,.002);
 auto rest=[&](Filter& f,V x,double& t,int k){for(int i=0;i<k;i++){V p=x+V{nz(g),nz(g),nz(g)};f.ev=0;f.step(p,{vn(g),vn(g),vn(g)},t,1);t+=u(g)<.22?.06:3.4;}t+=3.4;};
 { // asV10C2(): bit-identical to the frozen 1.0C.2 (random streams with faults, recoveries, bursts, gaps, invalid poses)
   std::mt19937 r(5);std::uniform_real_distribution<double> U(-1,1),P(0,1);bool same=true;
   for(int k=0;k<60&&same;k++){Filter a;asV10C2(a.P);c102ref::Filter b;double t=1000;V x{0,1,0},bias{},v{};
    for(int i=0;i<3000;i++){if(P(r)<.004)bias=bias+V{U(r),U(r),U(r)}*.06;if(P(r)<.003)bias={};if(P(r)<.01)v=V{U(r),U(r),U(r)}*(P(r)<.5?.05:1.2);
     x=x+v*.0034;V p=x+bias+V{U(r),U(r),U(r)}*.0003;double dt=P(r)<.2?.06:P(r)<.01?80:3.4;t+=dt;bool valid=P(r)>.001;
     if(valid){a.step(p,v,t,1);b.step({p.x,p.y,p.z},{v.x,v.y,v.z},t,1);}else{a.suspend(t,1);b.suspend(t,1);}
     if(std::fabs(a.correction.x-b.correction.x)+std::fabs(a.correction.y-b.correction.y)+std::fabs(a.correction.z-b.correction.z)>1e-12){same=false;break;}}}
   R(same,"asV10C2(): bit-identical corrections to the frozen 1.0C.2 (60 random streams x 3000 callbacks)");}
 { // segment latency is telemetry only: estimated at 288 Hz, the corrections are identical to a run without it
   Filter a=un(),b=un();b.P.lagSegMs=0;double t=1000;V x{0,1,0};std::vector<V> vh;bool same=true;
   for(int i=0;i<12000;i++){double s=std::sin(i*.02),c=std::cos(i*.02);V v{1.5*c,0,.6*s};x=x+v*.0034;vh.push_back(v);V rep=vh.size()>3?vh[vh.size()-4]:V{};
    V bias=i>6000?V{.12,0,0}:V{};a.step(x+bias,rep,t,1);b.step(x+bias,rep,t,1);t+=3.4;if(norm(a.correction-b.correction)>1e-12)same=false;}
   R(a.lagSegHat>.007&&a.lagSegHat<.017,"288 Hz: segment latency (~10 ms) estimated as telemetry");
   R(same&&a.lagHat==b.lagHat,"telemetry has no effect on the model or the corrections");}
 { // robust window onset: rest -> 1.9 m/s strokes with an 80 ms low-passed velocity: the coherent window is explained by latency
   auto strokes=[&](bool rd){Filter f=un();f.P.robustDetect=rd;double t=1000,dt=3.4;V x{0,1,0},vr{};
    for(int k=0;k<20;k++){for(double s=0;s<300;s+=dt){vr=vr*std::exp(-dt/80.);f.step(x,vr,t,1);t+=dt;}
     double dir=(k%2)?-1:1;for(double s=0;s<100;s+=dt){V v{1.9*dir,0,0};x=x+v*(dt*.001);vr=vr+(v-vr)*(1-std::exp(-dt/80.));f.step(x,vr,t,1);t+=dt;}}
    return f.applied;};
   R(strokes(false)>0,"without robustDetect: false window onset on lagging strokes (the case robustDetect removes)");
   R(strokes(true)==0,"robustDetect: no false onset on lagging strokes");}
 { // a real multi-frame fault at constant velocity is still detected by the window
   Filter f=un();double t=1000;V x{0,1,0};V v{.4,0,0};
   for(int i=0;i<400;i++){x=x+v*.0034;f.step(x,v,t,1);t+=3.4;}
   for(int k=1;k<=20;k++){x=x+v*.0034;f.step(x+V{0,.006*k,0},v,t,1);t+=3.4;}
   for(int i=0;i<50;i++){x=x+v*.0034;f.step(x+V{0,.12,0},v,t,1);t+=3.4;}
   R(norm(f.correction-V{0,-.12,0})<.01,"12 cm fault over 20 callbacks at 0.4 m/s detected by the coherent window");}
 { // frozen pose -> hard guard; drivers without velocity and the real repeated-velocity pattern never trigger it
   Filter f=un();asV10C3(f.P);double t=1000;V x{.4,.9,-.9};rest(f,x,t,600);f.step(x+V{.1,0,0},{},t,1);t+=3.4;rest(f,x+V{.1,0,0},t,300);   // 1.0C.3 semantics (1.0C.4 holds the active correction: filter104_tests.h)
   R(norm(f.correction-V{-.1,0,0})<.003,"fault corrected before the freeze");
   for(int i=0;i<25;i++){f.step(x+V{.1,0,0},{.2,.05,0},t,1);t+=3.4;}
   R(f.freezeGuards==1&&norm(f.correction)<1e-9&&f.recovering&&f.guard==1,"25 identical positions while velocity reports motion: frozen pose -> 0.8 guard, correction dropped");
   // 1.0C.3 stillSuspend (revised in this version, disclosed): after rest jitter was seen, >=12 identical positions are a
   // frozen pose whatever the velocity says; a noiseless synthetic hold (0.8/0.9 tests) and real rest (<=6 repeats) are not.
   Filter w=un();double tw=1000;rest(w,x,tw,600);for(int i=0;i<150;i++){w.step(x,{},tw,1);tw+=3.4;}
   R(w.freezeGuards>=1&&w.recovering&&w.guard==1,"identical positions with zero velocity after rest jitter: frozen pose -> 0.8 guard");
   Filter w2=un();double tw2=1000;V xw{0,1,0};for(int i=0;i<300;i++){xw=xw+V{.05,0,0}*.0034;w2.step(xw,{.05,0,0},tw2,1);tw2+=3.4;}
   for(int i=0;i<150;i++){w2.step(xw,{},tw2,1);tw2+=3.4;}
   R(w2.freezeGuards==0,"noiseless synthetic hold (no jitter ever seen): no freeze guard (0.8/0.9 test streams)");
   w2.step(xw+V{.12,0,0},{},tw2,1);R(norm(w2.correction-V{-.12,0,0})<.003,"fault after a noiseless hold still corrected");
   Filter w3=un();double tw3=1000;V pw=x;for(int i=0;i<3000;i++){if(i%9!=0)pw=x+V{nz(g),nz(g),nz(g)};w3.step(pw,{vn(g),vn(g),vn(g)},tw3,1);tw3+=3.4;}
   int rep=0;for(int i=0;i<6;i++){w3.step(pw,{vn(g),vn(g),vn(g)},tw3,1);tw3+=3.4;rep++;}
   R(w3.freezeGuards==0&&rep==6,"real-like rest with up to 6 identical repeats (max seen in both real captures): no freeze guard");
   Filter z=un();double tz=1000;V xz{.4,.9,-.9};for(int i=0;i<900;i++){z.step(xz+V{nz(g),nz(g),nz(g)},{},tz,1);tz+=3.4;}
   z.step(xz+V{0,.12,0},{},tz,1);R(z.freezeGuards==0&&norm(z.correction-V{0,-.12,0})<.003,"driver without velocity (always 0): no freeze, faults corrected");
   Filter q=un();double tq=1000;V xq{0,1,0};V vq{.3,0,0};for(int i=0;i<900;i++){if(i%3==0)vq=V{.3+.01*std::sin(i*.1),0,0};xq=xq+vq*.0034;q.step(xq+V{nz(g),nz(g),nz(g)},vq,tq,1);tq+=3.4;}
   R(q.freezeGuards==0&&q.recoveries==0,"velocity values repeated 3x (as in the real capture): no freeze guard");}
 { // passive-equivalent check: the static-context recurrence of the real L capture is unchanged by 1.0C.3
   Filter f=un();double t=1000;V x{.4,.9,-.9};rest(f,x,t,600);V d1{-.0406,-.0858,-.0725},d2{.0097,.0422,.0261},d3{-.0002,-.0444,-.0496};
   f.step(x+d1,{},t,1);t+=3.4;rest(f,x+d1,t,800);f.ev=0;f.step(x+d1+d2,{},t,1);t+=3.4;bool ab=(f.ev&EV_ABSORB);
   rest(f,x+d1+d2,t,1500);f.ev=0;f.step(x+d1+d2+d3,{},t,1);
   R(ab&&(f.ev&EV_STACK)&&(f.ev&EV_LOWSPEED)&&norm(f.correction+d1+d2+d3)<.004,"1.0C.3: absorb + same-callback recurrence stack as in 1.0C.2");}
 { // 1.0C.3 safe-direction releases (dev seed findings A-F-LOW-SPIKE, F-RECOV-INSTANT, A-F-SMALL-SERIES, F-MULTIFRAME)
   V x{.4,.9,-.9},J{0,.05,0};
   Filter a=un();double t=1000;rest(a,x,t,600);a.step(x+J,{},t,1);t+=3.4;R(norm(a.correction+J)<.002&&(a.ev&EV_LOWSPEED),"5 cm static onset (static rule)");
   a.step(x+J,{},t,1);a.ev=0;a.step(x,{},t+.06,1);R(norm(a.correction)<1e-9&&(a.ev&EV_RELEASE),"return arriving in a burst callback (0.06 ms): released in that same callback");
   Filter b=un();t=1000;rest(b,x,t,600);b.step(x+J,{},t,1);t+=3.4;b.step(x+J,{},t,1);t+=18;b.ev=0;b.step(x,{},t,1);
   R(norm(b.correction)<1e-9&&(b.ev&EV_RELEASE),"return after an 18 ms interval (kinematic bound hides it from the static rule): released at once");
   Filter c=un();asV10C3(c.P);t=1000;rest(c,x,t,600);V B{.05,0,0};c.step(x+B,{},t,1);t+=3.4;rest(c,x+B,t,300);
   c.step(x+B+V{0,0,.035},{},t,1);t+=3.4;rest(c,x+B+V{0,0,.035},t,25);   // un-acted 3.5 cm step: history no longer quiet
   bool kept=norm(c.correction+B)<.002;c.ev=0;c.step(x+B+V{-.03,.015,-.015},{},t,1);
   R(kept&&norm(c.correction)<1e-9&&c.reason==20&&c.stepReleases==1,"at-rest step the static rule cannot judge, keeping could be worse than native: watchdog release (reason 20)");
   Filter d=un();asV10C3(d.P);t=1000;rest(d,x,t,600);d.step(x+B,{},t,1);t+=3.4;rest(d,x+B,t,300);
   d.step(x+B+V{0,0,.035},{},t,1);t+=3.4;rest(d,x+B+V{0,0,.035},t,25);d.step(x+B+V{.045,0,.035},{},t,1);
   R(norm(d.correction+B)<.002&&d.stepReleases==0,"step along the corrected bias (multi-frame growth): correction kept, no watchdog release");
   Filter e=un();asV10C2(e.P);t=1000;rest(e,x,t,600);e.step(x+B,{},t,1);t+=3.4;rest(e,x+B,t,300);
   e.step(x+B+V{0,0,.035},{},t,1);t+=3.4;rest(e,x+B+V{0,0,.035},t,25);e.step(x+B+V{-.03,.015,-.015},{},t,1);
   R(norm(e.correction+B)<.002,"asV10C2: the same at-rest step keeps the correction (1.0C.2: output 36.7 mm vs native 28.7 mm if it is a tracking step)");}
 return n;
}
}

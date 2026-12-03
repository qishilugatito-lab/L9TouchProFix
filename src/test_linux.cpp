// L9 Touch Pro Fix 1.0C.5 - Linux subset of test.cpp (no Windows/OpenVR): filter, event logger, IPC session, 1.0C.2-1.0C.4 estimator additions.
#include "common.h"
#include <random>
#include <iostream>
#include <cstdlib>
#include <cstring>
#include <chrono>
#include <vector>
#include "eventlog_tests.h"
#include "ipc_tests.h"
#include "filter102_tests.h"
#include "filter103_tests.h"
#include "filter104_tests.h"
#include "filter105_tests.h"
namespace baseline {
#include "baseline_v09_common.h"
}
static void reqFn(bool,const char*);
static int checks=0;
void require(bool x,const char* label){checks++;if(!x){std::cerr<<"FAIL "<<label<<"\n";std::exit(1);}}

bool eq(V a,V b,double tol=1e-8){return norm(a-b)<tol;}
Filter unarmed(){Filter f;f.P.armGate=false;return f;}
// Feed n samples of a still hand at position x from time t (ms), step dt.
double still(Filter& f,V x,double t,int n,double dt=14,uint32_t mode=1){for(int i=0;i<n;i++){f.step(x,{},t,mode);t+=dt;}return t;}
int main(){
 std::mt19937 rng(7);std::uniform_real_distribution<double> d(-1,1),m(.08,.35);
 // ---- 0.9 regressions, same inputs (arming gate disabled where 0.9 had no pre-roll)
 for(int i=0;i<1000;i++){
  V j{d(rng),d(rng),d(rng)};j=j*(m(rng)/norm(j));Filter f=unarmed();
  f.step({}, {},1000,1);f.step(j,{},1016,1);
  require(eq(f.correction,j*(-1))&&f.applied==1&&f.lastWindow==16,"same pose update without ADB");
  f.step({}, {},1032,1);require(eq(f.correction,{}),"inverse recovery");
 }
 Filter f=unarmed();f.step({}, {},1000,1);
 for(int i=1;i<=5;i++)f.step({.02*i,0,0},{},1000+16*i,1);
 require(eq(f.correction,{-.1,0,0})&&f.applied==1&&f.lastWindow<=120,"progressive coherent drift");
 f.reset();f.step({}, {},1000,2);f.step({0,.06,0},{},1016,2);require(eq(f.correction,{0,-.06,0}),"sensitive small jump");
 f.reset();f.step({}, {},1000,1);f.step({0,.06,0},{},1016,1);require(eq(f.correction,{}),"normal threshold");
 f.reset();for(int i=0;i<3000;i++){double t=i*.008;f.step({.4*std::sin(3*t),.2*std::cos(3*t),.1*t},{1.2*std::cos(3*t),-.6*std::sin(3*t),.1},1000+i*8,1);}require(f.applied==0,"coherent normal movement");
 f.reset();f.step({}, {5,0,0},1000,1);f.step({.15,0,0},{5,0,0},1016,1);require(eq(f.correction,{}),"fast motion gate");
 f.reset();f.step({}, {},1000,1);f.step({.2,0,0},{},1400,1);require(eq(f.correction,{}),"long tracking gap not extrapolated");
// ---- 0.8/0.9 recovery guard regressions from a volunteer's v07 CSV (100 ms snapshots interpolated, not full rate)
 Filter g=unarmed();g.step({}, {},1000,1);g.step({-.030972,-.082652,-.071255},{},1014,1);
 require(g.applied==1,"first fault corrected");
 g.suspend(2000);g.suspend(3600);
 V pts[]={{-.114102,.923987,-.374},{-.112267,.930607,-.372237},{-.104168,.960043,-.364895},{-.073750,1.074680,-.335984},{-.049966,1.166550,-.313672},{-.041654,1.200520,-.305336},{-.040584,1.206490,-.305383}};
 for(int k=0;k<6;k++)for(int i=0;i<7;i++){double a=i/7.;g.step(pts[k]*(1-a)+pts[k+1]*a,{},3614+(k*7+i)*14,1);require(eq(g.correction,{}),"native recovery one pass through");}
 require(g.applied==1,"no new corrections during first recovery");
 g.suspend(19000);
 V pts2[]={{-.271962,.941156,-.381446},{-.257772,.956408,-.377788},{-.193177,1.032860,-.359423},{-.100223,1.133480,-.328702},{-.056959,1.176220,-.318857},{-.054366,1.190610,-.316974}};
 for(int k=0;k<5;k++)for(int i=0;i<7;i++){double a=i/7.;g.step(pts2[k]*(1-a)+pts2[k+1]*a,{},19014+(k*7+i)*14,1);require(eq(g.correction,{}),"native recovery two pass through");}
 for(int i=0;i<150;i++)g.step(pts2[5],{},19520+14*i,1);
 require(!g.recovering,"rearmed after stable tracking");
 g.step(pts2[5]+V{.11,0,0},{},21620,1);require(eq(g.correction,{-.11,0,0}),"new fault corrected after rearm");
 // 1.0C: a second clean single-pose discontinuity while active is followed (0.9 blocked it), bounded 45 cm
 g.step(pts2[5]+V{.11,.12,0},{},21634,1);require(eq(g.correction,{-.11,-.12,0})&&g.stacked==1,"second discontinuity followed");
 g.step(pts2[5]+V{.11,.12,.44},{},21648,1);require(eq(g.correction,{-.11,-.12,0}),"stack limited to 45 cm total");
 Filter f2=unarmed();f2.step({}, {},1000,1);f2.step({.11,0,0},{},1014,1);f2.step({.12,0,0},{},1028,1);
 require(eq(f2.correction,{-.12,0,0}),"bounded initial refinement (0.9)");
 f2.step({.14,0,0},{},1042,1);require(eq(f2.correction,{-.14,0,0})&&f2.continued==1,"continuation of a jump still in progress");
 for(int i=0;i<12;i++)f2.step({.14+.02*(i+1),0,0},{},1056+14*i,1);
 require(norm(f2.correction)<=2*.11+.025+std::min(.05,.5*.11)+1e-9&&norm(f2.correction)<.30,"continuation+creep bounded by the first jump");
 // ---- 1.0C new behaviour
 {Filter a;double t=still(a,{0,1,0},1000,10);a.step({.12,1,0},{},t,1);require(eq(a.correction,{}),"arming: no offset before tracking stable");
  t=still(a,{.12,1,0},t+14,120);a.step({.24,1,0},{},t,1);require(eq(a.correction,{-.12,0,0}),"arming: armed after 1 s + 0.5 s stable");}
 {Filter a=unarmed();double t=still(a,{0,1,0},1000,60);a.step({0,1.11,0},{},t,1);t+=14;t=still(a,{0,1.11,0},t,100);
  for(int i=1;i<=15;i++){a.step({0,1+.11*(1-i/15.),0},{},t,1);t+=14;}t=still(a,{0,1,0},t,60);
  require(norm(a.correction)<.01,"gradual native recovery without invalid flag releases (0.9 kept 11 cm)");}
 {Filter a=unarmed();double t=still(a,{0,1,0},1000,60);a.step({.12,1,0},{},t,1);t=still(a,{.12,1,0},t+14,50);
  t+=150;a.step({0,1,0},{},t,1);t=still(a,{0,1,0},t+14,60);require(eq(a.correction,{})&&a.gapReleased==1,"native recovery inside 150 ms gap released");}
 {Filter a=unarmed();double t=still(a,{0,1,0},1000,60);a.step({.12,1,0},{},t,1);t=still(a,{.12,1,0},t+14,50);
  t+=300;t=still(a,{.12,1,0},t,200);require(eq(a.correction,{-.12,0,0})&&a.gapKept==1,"fault kept across 300 ms hitch at rest");}
 {Filter a=unarmed();double t=1000;V x{0,1,0};
  for(int i=0;i<40;i++){x=x+V{.035,0,0};a.step(x,{2.5,0,0},t,1);t+=14;}            // fast swing 2.5 m/s
  a.step(x+V{0,.12,0},{2.5,0,0},t,1);t+=14;                                       // onset hidden by the speed gate
  for(int i=0;i<10;i++){x=x+V{.035*(1-i/10.),0,0};a.step(x+V{0,.12,0},{2.5*(1-(i+1)/10.),0,0},t,1);t+=14;}
  t=still(a,x+V{0,.12,0},t,60);a.step(x,{},t,1);t=still(a,x,t+14,30);
  require(eq(a.correction,{})&&a.returns==1,"native return of a missed displacement is not 'corrected'");}
 {Filter a=unarmed();double t=1000;V x{0,1,0};
  for(int i=0;i<30;i++){x=x+V{.098,0,0};a.step(x,{7,0,0},t,1);t+=14;}
  for(int i=0;i<2;i++){x=x+V{.098,0,0};a.step(x,{0,0,0},t,1);t+=14;}               // velocity dropout at 7 m/s (0.9: 9.8 cm FP)
  require(eq(a.correction,{})&&a.implausible>=1,"velocity dropout is not a fault");}
 // ---- 1.0C.1 callback-time hygiene (estimator time = callback arrival; poseTimeOffset only logged)
 {Filter a=unarmed();double t=still(a,{0,1,0},1000,30);uint64_t d0=a.duplicates;a.step({0,1,0},{},t-14,1);require(a.duplicates==d0+1&&a.bursts==0,"same-time repeat of the last pose is a duplicate");
  a.step({0,1,0},{},t-14+.3,1);require(a.duplicates==d0+2,"duplicate callback ignored");
  a.step({0,1.001,0},{},t-14+.6,1);require(a.bursts==1,"burst callback (<1.5 ms) not used as baseline");
  a.step({0,1,0},{},t-100,1);require(a.outOfOrder==1&&eq(a.correction,{}),"out-of-order callback ignored, no correction");
  a.step({0,1.12,0},{},t+1,1);require(eq(a.correction,{0,-.12,0}),"fault after time anomalies still corrected on the next valid pose");}
 {Filter a=unarmed();double t=1000;V x{0,1,0};   // alternating burst arrival (2 poses 0.5 ms apart, then 27 ms gap) at 1 m/s
  for(int i=0;i<200;i++){x=x+V{.014,0,0};a.step(x,{1,0,0},t,1);t+=(i%2)?27.5:.5;}
  require(a.applied==0&&a.bursts>=99,"burst cadence at 1 m/s: no false correction");}
 // ---- 1.0C.1 lagging velocity: real reaches with velocity delayed 30 ms are not faults or recoveries
 {Filter a=unarmed();double t=1000;V x{0,1,0};std::vector<V> vh;
  for(int i=0;i<3000;i++){double s=std::sin(i*.08),c=std::cos(i*.08);V v{1.5*c,0,.6*s};x=x+v*(.014);vh.push_back(v);V rep=vh.size()>2?vh[vh.size()-3]:V{};a.step(x,rep,t,1);t+=14;}
  require(a.applied==0&&a.lagHat>.015&&a.lagHat<.045,"velocity latency estimated (~28 ms) and no false correction");}
 {Filter a=unarmed();double t=1000;V x{0,1,0};std::vector<V> vh;auto run=[&](int n,V bias){for(int i=0;i<n;i++){double s=std::sin(i*.07);V v{1.6*s,0,0};x=x+v*.014;vh.push_back(v);V rep=vh.size()>2?vh[vh.size()-3]:V{};a.step(x+bias,rep,t,1);t+=14;}};
  run(800,{});while(norm(vh.back())>.05)run(1,{});            // learn the latency during normal reaches
  for(int i=0;i<40;i++){vh.push_back({});a.step(x,{},t,1);t+=14;}
  a.step(x+V{.15,0,0},{},t,1);t+=14;require(eq(a.correction,{-.15,0,0}),"fault corrected between reaches");
  run(800,{.15,0,0});
  require(norm(a.correction-V{-.15,0,0})<.02,"lagging reaches along the fault axis while corrected: correction kept");}
 {Filter a=unarmed();double t=1000;V x{0,1,0};
  for(int i=0;i<30;i++){x=x+V{.014,0,0};a.step(x,{1,0,0},t,1);t+=14;}
  x=x+V{.014,0,0};a.step(x,{0,0,0},t,1);t+=14;x=x+V{.014,0,0};a.step(x,{1,0,0},t,1);t+=14;
  require(a.velHolds==1&&a.applied==0&&norm(a.residual)<.005,"single velocity dropout held, residual stays small");}
 // ---- 1.0C.1 events of a step (driver logs these with exact sequence)
 {Filter a=unarmed();double t=still(a,{0,1,0},1000,30);a.ev=0;a.step({0,1.1,0},{},t,1);require((a.ev&EV_DETECT)!=0,"detect event bit");
  a.ev=0;a.step({0,1,0},{},t+14,1);require((a.ev&EV_RELEASE)&&(a.ev&EV_GUARD),"release + guard event bits");}
 {// controller roles
  int cls[16]{},role[16]{};cls[0]=1;cls[3]=2;role[3]=1;cls[4]=2;role[4]=2;uint32_t o[2];resolveRoles(cls,role,16,o);require(o[0]==3&&o[1]==4,"one left + one right");
  cls[5]=2;role[5]=1;resolveRoles(cls,role,16,o);require(o[0]==0xffffffffu&&o[1]==4,"two left controllers -> left not handled");
  cls[3]=3;cls[5]=3;resolveRoles(cls,role,16,o);require(o[0]==0xffffffffu,"trackers are not controllers");}
 // ---- real event logger (shared header, also run on Linux)
 checks+=evtest::run(reqFn);
 checks+=ipctest::run(reqFn);
 checks+=f102test::run(reqFn);
 checks+=f103test::run(reqFn);
 checks+=f104test::run(reqFn);
 checks+=f105test::run(reqFn);
 // ---- same-input comparison with the exact 0.9 filter (0.9 test.cpp shape)
 double e9=0,e10=0,max10=0;unsigned better=0,worse=0;
 std::uniform_real_distribution<double> noise(-.001,.001);
 for(int k=0;k<500;k++){
  V direction{d(rng),d(rng),d(rng)};direction=direction*(1/norm(direction));
  V v0{d(rng)*.35,d(rng)*.35,d(rng)*.35};V accel{d(rng)*1.2,d(rng)*1.2,d(rng)*1.2};
  Filter cur=unarmed();baseline::Filter old;V actual{},bias{};
  for(int i=0;i<=12;i++){double t=i*.01;actual=v0*t+accel*(.5*t*t);V velocity=v0+accel*t;bias=direction*(i==12?.15:i>=10?.03:0);
   V raw=actual+bias+V{noise(rng),noise(rng),noise(rng)};cur.step(raw,velocity,1000+i*10,1);old.step({raw.x,raw.y,raw.z},{velocity.x,velocity.y,velocity.z},1000+i*10,1);}
  require(cur.applied==1&&old.applied==1,"both detect same frame");
  double a=norm(bias+cur.correction),b=norm(bias+V{old.correction.x,old.correction.y,old.correction.z});
  e10+=a;e9+=b;max10=std::max(max10,a);if(a<b-1e-4)better++;if(a>b+1e-4)worse++;
 }
 require(e10<=e9*1.02,"1.0C not worse than 0.9 on the 0.9 synthetic case");
 // ---- CPU / memory
 {Filter a=unarmed();baseline::Filter b;std::mt19937 r2(3);std::uniform_real_distribution<double> u(-1,1);
  const int N=2000000;auto t0=std::chrono::steady_clock::now();for(int i=0;i<N;i++){double tt=i*11.1;a.step({.3*std::sin(tt*.003),1+.2*std::cos(tt*.002),u(r2)*.0005},{.9*std::cos(tt*.003),-.4*std::sin(tt*.002),0},1000+tt,1);}
  auto t1=std::chrono::steady_clock::now();for(int i=0;i<N;i++){double tt=i*11.1;b.step({.3*std::sin(tt*.003),1+.2*std::cos(tt*.002),u(r2)*.0005},{.9*std::cos(tt*.003),-.4*std::sin(tt*.002),0},1000+tt,1);}
  auto t2=std::chrono::steady_clock::now();
  std::cout<<"CPU Filter::step (normal motion, no events): v1.0C "<<std::chrono::duration<double,std::nano>(t1-t0).count()/N<<" ns, v0.9 "<<std::chrono::duration<double,std::nano>(t2-t1).count()/N<<" ns; sizeof(Filter) v1.0C "<<sizeof(Filter)<<" B, v0.9 "<<sizeof(baseline::Filter)<<" B; sizeof(Shared) "<<sizeof(Shared)<<" B\n";}
 std::cout<<"COMPARISON 0.9 synthetic case (500, precursor 3 cm + jump 12 cm): mean v0.9 mm="<<e9*2<<" v1.0C mm="<<e10*2<<" worst v1.0C mm="<<max10*1000<<" better="<<better<<" worse="<<worse<<"\n";
 std::cout<<"PASS "<<checks<<" checks (Linux subset, 1.0C.5 sources; driver/hook tests are Windows-only): 0.9 regressions (1000 jumps, recoveries, drift window, sensitive, normal motion, fast gate, gaps, hook, isolation L/R/HMD/unknown, rotation untouched, manual, watchdog, OFF, factory, CSV recoveries x2, guard, refinement) + 1.0C (stacking, continuation, arming, gradual recovery, gap keep/release, missed-onset return, dropout) + 1.0C.1 (time hygiene, bursts, lag estimate, lagging reaches, velocity hold, event bits, older drivers 0.9/1.0C, fail-closed late load, passive shadow mode, exact event sequence, roles, ring overrun, event logger)\n";
}

static void reqFn(bool x,const char* m){require(x,m);}

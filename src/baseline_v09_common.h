#pragma once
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
struct Filter{
 V prev{},vel{},correction{},lastJump{},residual{};
 double last=0,peak=0,lastWindow=0,lastSpeed=0;
 uint64_t applied=0,blocked=0,gaps=0,recoveries=0;
 uint32_t reason=0;
 bool have=false, recovering=false;
 double until=0,stableSince=0,episode=0;
 V firstJump{}, refinement{}; double fitSpread=0,fitSpan=0;uint32_t fitAnchors=0; V integrated{}; struct Anchor{double t;V p,motion;}; Anchor anchors[32]{};unsigned ah=0,ac=0;
 struct Slice{double start=0,end=0,n=0;V r{};};
 Slice hist[32]{}; unsigned head=0,count=0;
 void clearHistory(){head=count=0;} void clearAnchors(){ah=ac=0;integrated={};} void remember(V p,double t){anchors[ah]={t,p,integrated};ah=(ah+1)%32;ac=std::min(ac+1,32u);}
 void reset(){*this=Filter{};}
 void suspend(double t){
  if(!recovering)recoveries++;
  recovering=true;until=t+1500;stableSince=0;have=false;clearHistory();clearAnchors();
  correction={};firstJump={};refinement={};episode=0;reason=6;
 }
 void step(V p,V v,double t,uint32_t mode){
  if(!mode){reset();return;}
  if(!finite(p)||!finite(v)||!std::isfinite(t)){suspend(t);return;}
  double dt=t-last;
  if(!have){prev=p;vel=v;last=t;have=true;remember(p,t);return;}
  if(dt<=0)return;
  if(dt>60){
   gaps++;
   if(dt>250){suspend(t);}
   else{clearHistory();clearAnchors();stableSince=0;reason=4;}
   prev=p;vel=v;last=t;have=true;remember(p,t);return;
  }
  V motion=(v+vel)*(dt*.0005);integrated=integrated+motion; V r=p-prev-motion;
  double n=norm(r),speed=std::max(norm(v),norm(vel));
  prev=p;vel=v;last=t;residual=r;lastSpeed=speed;peak=std::max(peak,n);
  if(recovering){
   if(n>.012||speed>1.5)stableSince=0;
   else if(!stableSince)stableSince=t;
   reason=6;
   if(t>=until&&stableSince&&t-stableSince>=500){recovering=false;clearHistory();clearAnchors();remember(p,t);reason=7;}
   return;
  }
  double instant=mode==2?.05:.075, window=mode==2?.065:.09;
  if(speed>2.0||n>.45){if(n>=instant){blocked++;reason=1;}clearHistory();clearAnchors();return;}
  // One episode at a time. Never stack unrelated offsets.
  if(norm(correction)>.035){
   // Refine only small, aligned continuation of the initial jump during 100ms.
   if(t-episode<=100&&n>=.003&&n<=.035&&speed<.12&&
      dot(r,firstJump)>.8*n*norm(firstJump)){
    V nextRef=refinement+r;
    if(norm(nextRef)<=.025&&norm(correction-r)<=.45){
     correction=correction-r;refinement=nextRef;reason=8;clearHistory();return;
    }
   }
   // Permit a reciprocal discontinuity, but do not freeze native recovery.
   if(n>=instant&&norm(correction-r)<=.045){suspend(t);reason=7;return;}
   if(n>=instant){blocked++;reason=9;}
   clearHistory();return;
  }
  V candidate{}; double span=0;
  if(n>=instant){candidate=r;span=dt;}
  else{
   hist[head]={t-dt,t,n,r};head=(head+1)%32;count=std::min(count+1,32u);
   V sum{};double length=0;
   for(unsigned j=0;j<count;j++){
    const auto& s=hist[(head+31-j)%32];
    double age=t-s.start;if(age>120)break;
    sum=sum+s.r;length+=s.n;double sn=norm(sum);
    if(age>=24&&sn>=window&&sn<=.45&&length>0&&sn/length>=.82){candidate=sum;span=age;break;}
   }
  }
    if(span){
   // Robust pre-event consensus. Project each historical raw position to
   // now by trapezoidal integration of reported velocity, then take the
   // coordinate median. No future samples, no waiting for ADB.
   fitAnchors=0;fitSpread=0;fitSpan=0;
   V pred[32]{};double xx[32],yy[32],zz[32];unsigned k=0;double ageMax=0;
   for(unsigned j=0;j<ac;j++){
    const auto& a=anchors[(ah+31-j)%32];double age=t-a.t;
    if(age>110)break;
    if(age<dt*.5)continue;
    V estimate=a.p+(integrated-a.motion);
    if(!finite(estimate))continue;
    pred[k]=estimate;xx[k]=estimate.x;yy[k]=estimate.y;zz[k]=estimate.z;k++;ageMax=std::max(ageMax,age);
   }
   if(k>=4&&ageMax>=40){
    auto med=[k](double* a){std::sort(a,a+k);return (a[(k-1)/2]+a[k/2])*.5;};
    V consensus{med(xx),med(yy),med(zz)};
    double dev[32];for(unsigned j=0;j<k;j++)dev[j]=norm(pred[j]-consensus);
    double spread=med(dev);V proposal=p-consensus;
    // Only adjust a detected jump when the historical estimates agree,
    // and when the change to the causal detector is bounded.
    if(spread<=.012&&norm(proposal-candidate)<=.055&&norm(proposal)>=.045&&norm(proposal)<=.45&&dot(proposal,candidate)>0){
     candidate=proposal;fitAnchors=k;fitSpread=spread;fitSpan=ageMax;
    }
   }
   if(finite(candidate)&&norm(candidate)<=.45){
    correction=candidate*(-1);firstJump=candidate;refinement={};episode=t;
    lastJump=candidate;lastWindow=span;applied++;reason=2;
   }else{blocked++;reason=3;}
   clearHistory();clearAnchors(); }else remember(p,t); } };
struct HandStatus{
 uint32_t index=0xffffffffu,valid=0,epoch=0,reason=0;
 uint64_t count=0,accepted=0,blocked=0,gaps=0,recoveries=0;
 V raw{},applied{},worldRaw{},worldApplied{},jump{},residual{};
 double peak=0,windowMs=0,speed=0,fitSpread=0,fitSpan=0;uint32_t fitAnchors=0;
};
struct Shared{
 uint32_t magic=0x4c390909,version=4;uint64_t heartbeat=0,driverTick=0;
 uint32_t enabled=0,automatic=0,reset=0,hookCount=0;
 uint64_t event[2]{},adbCount[2]{},clearCount[2]{};double mag[2]{};
 V manual[2]{};HandStatus status[2]{};
};


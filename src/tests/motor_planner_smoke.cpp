#include "MotionPlanner.h"
#include <cassert>
#include <iostream>
#include <cmath>
#include <algorithm>
using namespace mm;
int main(){
 for(unsigned n: {1u,10u,100u,1000u,10000u}) for(unsigned stop: {0u,1u,5u,50u,500u,5000u}) {
  MotionPlanner p; MotionConfig c; c.acceleration=1000;c.deceleration=2000;c.brakeAcceleration=10;
  assert(p.begin(n,c)); unsigned i=0; for(;i<=n;++i){if(i==stop)p.requestStop(); if(p.sample(i).complete)break;} assert(i<=n); }
 MotionPlanner p; MotionConfig c; assert(p.beginContinuous(c)); for(unsigned i=0;i<100;++i)assert(!p.sample(i).complete);p.requestStop();unsigned i=100;while(!p.sample(i).complete && i<10000)++i;assert(i<10000);
 assert(p.begin(10000,c)); for(unsigned j=0;j<100;++j)assert(!p.sample(j).complete);assert(p.setCruiseSpeed(200));for(unsigned j=100;j<10000;++j)assert(!p.sample(j).complete);assert(p.sample(10000).complete);
 std::cout<<"32 existing planner cases passed\n";
 // A 4000-step harmonic half-swing with a 1000 steps/s peak.
 MotionConfig swing{32,1000,500,500,800,true};
 assert(p.begin(4000,swing));
 double duration=0; uint64_t previous=0;
 for (uint32_t i=0;i<4000;++i) {
    auto sample=p.sample(i); assert(!sample.complete);
    assert(sample.speedSquared<=1000000);
    if (i) assert(std::abs(double(sample.speedSquared)-previous)<=1100); // Q16 rounding tolerance
    if (i==1000 || i==3000) assert(std::abs(double(sample.speedSquared)-750000)<100);
    if (i==2000) assert(sample.speedSquared==1000000);
    duration+=1.0/std::max(32.0,std::sqrt(double(sample.speedSquared)));
    previous=sample.speedSquared;
 }
 assert(p.sample(4000).complete);
 assert(std::abs(duration-3.141592653589793*4000/2000)<0.2);
 std::cout<<"PASS: harmonic curve, symmetry, acceleration envelope, exact endpoint, integrated duration "<<duration<<" s\n";
 assert(p.begin(4000,swing));
 for (uint32_t i=0;i<1000;++i) assert(!p.sample(i).complete);
 p.requestStop(); i=1000; while(i<=4000 && !p.sample(i).complete) ++i;
 assert(i<4000);
 assert(p.begin(4000,swing));
 for (uint32_t j=0;j<1000;++j) assert(!p.sample(j).complete);
 assert(p.setCruiseSpeed(200));
 for (uint32_t j=1000;j<4000;++j) {auto a=p.sample(j);assert(!a.complete);if(j>2000)assert(a.speedSquared<=40000);}
 assert(p.sample(4000).complete);
 // New finite profile cannot leak into subsequent ordinary moves or continuous operation.
 assert(p.begin(4000,MotionConfig{32,1000,500,500,800,false}));
 assert(p.sample(1000).speedSquared==1000000);
 assert(p.beginContinuous(swing)); assert(p.sample(10000).speedSquared==1000000);
 std::cout<<"PASS: harmonic stop, cruise reduction and ordinary/continuous profile isolation\n";
 // Large distances, extreme caps and short moves cannot overflow fixed point calculations.
 MotionConfig huge{100,UINT32_MAX,UINT32_MAX,UINT32_MAX,UINT32_MAX,true};
 assert(p.begin(UINT32_MAX,huge)); auto center=p.sample(UINT32_MAX/2); assert(!center.complete && center.speedSquared>0);
 assert(p.sample(UINT32_MAX).complete);
 for (uint32_t n: {1u,2u,3u,10u}) {assert(p.begin(n,swing));for(uint32_t j=0;j<n;++j)assert(!p.sample(j).complete);assert(p.sample(n).complete);}
 std::cout<<"PASS: fixed point overflow boundary and short moves\n";
}

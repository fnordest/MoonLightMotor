#include "MotionPlanner.h"
#include <cassert>
#include <iostream>
using namespace mm;
int main(){
 for(unsigned n: {1u,10u,100u,1000u,10000u}) for(unsigned stop: {0u,1u,5u,50u,500u,5000u}) {
  MotionPlanner p; MotionConfig c; c.acceleration=1000;c.deceleration=2000;c.brakeAcceleration=10;
  assert(p.begin(n,c)); unsigned i=0; for(;i<=n;++i){if(i==stop)p.requestStop(); if(p.sample(i).complete)break;} assert(i<=n); }
 MotionPlanner p; MotionConfig c; assert(p.beginContinuous(c)); for(unsigned i=0;i<100;++i)assert(!p.sample(i).complete);p.requestStop();unsigned i=100;while(!p.sample(i).complete && i<10000)++i;assert(i<10000);
 assert(p.begin(10000,c)); for(unsigned j=0;j<100;++j)assert(!p.sample(j).complete);assert(p.setCruiseSpeed(200));for(unsigned j=100;j<10000;++j)assert(!p.sample(j).complete);assert(p.sample(10000).complete);
 std::cout<<"32 planner cases passed\n";
}

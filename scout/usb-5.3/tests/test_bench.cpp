// No serial or hardware dependencies. Use synthetic 1 ms samples only.
#include "../Jumper/V22_Manual_Link/Control.h"
#include "../Jumper/V22_Manual_Link/Protocol.h"
#include <climits>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <initializer_list>

using namespace Bench;
#define CHECK(x) do { if(!(x)) { \
  std::fprintf(stderr,"%s:%d failed %s\n",__func__,__LINE__,#x); std::exit(1); \
} } while(false)

struct Rig {
  Control c;
  Input s{123,7400,{110000,-80000},true,true,true};
  void step(unsigned moving=3, unsigned heartbeat=7){
    ++s.ms;
    for(unsigned i=0;i<2;i++)if(c.axis(i).running && (moving&(1u<<i)))s.ticks[i]+=i ? -2 : 3;
    c.tick(s);
    if(s.ms%60==0){
      for(unsigned i=0;i<2;i++)if(heartbeat&(1u<<i))c.keep(s.ms,c.axis(i).id);
      if(heartbeat&4)c.keep(s.ms,c.servoId());
    }
    CHECK(!c.servoId() || !c.enabled());
    if(!c.servoId())CHECK(!c.servoPose().angle && !c.servoPose().widthUs);
    for(unsigned i=0;i<2;i++)CHECK(!c.axis(i).running || c.axis(i).id!=0);
  }
  void run(int ms,unsigned moving=3,unsigned heartbeat=7){
    while(ms-->0)step(moving,heartbeat);
  }
  void why(const char *expected){
    CHECK(std::strcmp(c.reason,expected)==0);
  }
  void fault(const char* expected){
    why(expected);
    CHECK(c.idle() && c.locked && !c.ready(s));
    CHECK(!c.keep(s.ms,5));
    CHECK(!c.start(s,Wheel,9) && !c.start(s,Loader,9) && !c.start(s,ServoPull,9));
    c.stopOne(s.ms,Wheel);
    CHECK(c.locked);
    c.stop(s.ms);
    CHECK(c.idle() && !c.locked);
  }
};

static void packets(){
  for(const char* msg:{"W 42 90 9","L 42 90 9","P 42 90 9","H 42 90 9","R 42 90 9","C 42 90 9","K 42 90 9"}){
    Packet p;
    CHECK(p.parse(msg));
    CHECK(p.op==*msg && p.boot==42 && p.stamp==90 && p.id==9);
    CHECK(p.valid(42,270) && !p.valid(42,271) && !p.valid(42,89) && !p.valid(41,91));
  }
  Packet p;
  CHECK(p.parse("L 4294967295 4294967287 4294967295"));
  CHECK(p.valid(UINT32_MAX,10));
  for(const char* msg:{"","STOP","S 42 90 9","C 42 90 9 90","C 42 90 0","P 42 90 9 110","H 42 90 0","R 42 90 9x","D 42 90 9","L 42 90 9 5","L 42 90 9 ","W 1 2 0",
       "W 42 90 -1","W +42 90 12","W","K 1","K 2 2","Z 42 90 9","Z 42 90 0","Z 42 90 1 2","W  1 2 3","L 42 5 4294967296",
       "L 1 04294967295 4","L 1 4294967296 4","L 4294967296 5 4","L1 2 3","S 1 2 3x"}){
    Packet q;
    CHECK(!q.parse(msg));
  }
}

static void positions(){
  Rig r;
  struct Sample {const char* msg; Channel channel; unsigned angle, us;};
  const Sample cases[]={{"P 42 0 1",ServoPull,170,2296},{"H 42 0 2",ServoLock,80,1368},
                        {"R 42 0 3",ServoRelease,110,1678},{"C 42 0 4",ServoCenter,90,1472}};
  for(auto item:cases){
    Packet p;
    CHECK(p.parse(item.msg) && p.channel()==item.channel);
    CHECK(r.c.start(r.s,p.channel(),p.id));
    for(unsigned i=0;i<Invalid;i++)CHECK(!r.c.start(r.s,i,99));
    r.run(SERVO_MS-1);
    CHECK(r.c.servoId()==p.id && !r.c.enabled());
    CHECK(r.c.servoPose().angle==item.angle && r.c.servoPose().widthUs==item.us);
    r.step();
    r.why("DONE");
    CHECK(r.c.idle() && !r.c.start(r.s,p.channel(),p.id));
    CHECK(r.c.start(r.s,p.channel(),p.id+10));
    r.c.stop(r.s.ms);
    CHECK(r.c.idle() && !r.c.servoPose().angle && !r.c.servoPose().widthUs);
    r.run(SERVO_MS);
    CHECK(r.c.idle());
  }
}

static void interlocks(){
  Rig r;
  r.run(5000);
  CHECK(r.c.idle() && r.c.ready(r.s));
  CHECK(!r.c.start(r.s,Invalid,17) && !r.c.start(r.s,Wheel,0));
  CHECK(r.c.start(r.s,ServoPull,5));
  CHECK(!r.c.start(r.s,Wheel,7) && !r.c.start(r.s,Loader,7) && !r.c.start(r.s,ServoPull,7));
  r.c.stopOne(r.s.ms,Loader);
  r.run(799);
  CHECK(r.c.servoId()==5 && !r.c.enabled());
  r.step();
  r.why("DONE");
  CHECK(r.c.idle() && !r.c.start(r.s,Wheel,5));
  CHECK(r.c.start(r.s,Wheel,6));
  CHECK(!r.c.start(r.s,ServoPull,7) && !r.c.start(r.s,Loader,6) && !r.c.start(r.s,Wheel,7));
  r.run(2);
  r.c.awake(r.s.ms);
  r.run(7);
  CHECK(!r.c.axis(Wheel).running);
  r.step();
  CHECK(r.c.axis(Wheel).running);
  r.c.stop(r.s.ms);
  r.run(10);
  CHECK(r.c.idle() && r.c.start(r.s,ServoPull,7));
  r.c.stop(r.s.ms);
  CHECK(!r.c.start(r.s,ServoPull,7) && !r.c.start(r.s,Wheel,5));
  CHECK(r.c.idle());
}

static void axes(){
  for(unsigned first=0;first<2;first++){
    Rig r;
    const unsigned other=1-first;
    CHECK(r.c.start(r.s,first,1));
    r.run(108);
    auto &a=r.c.axis(first), &b=r.c.axis(other);
    const int per= first ? -2:3;
    CHECK(a.delta==per*100 && b.delta==0);
    CHECK(r.c.start(r.s,other,2));
    r.run(108);
    CHECK(a.delta==per*208 && b.delta==(other?-200:300));
    CHECK(a.id==1 && b.id==2);
    CHECK(!r.c.start(r.s,ServoPull,3));
    r.c.stopOne(r.s.ms,first);
    CHECK(!a.id && !a.running && b.id==2 && b.running);
    CHECK(a.remaining(r.s.ms)==0 && b.remaining(r.s.ms)==14900);
    r.run(149);
    r.s.ticks[first]+=per;
    r.step();
    CHECK(a.delta==per*209);
    r.s.ticks[first]+=per;
    r.step();
    CHECK(a.delta==per*209 && b.delta==(other?-502:753));
    CHECK(r.c.start(r.s,first,3));
    CHECK(a.delta==0 && b.delta==(other?-502:753));
    r.run(28);
    CHECK(a.delta==per*20 && b.delta==(other?-558:837));
    r.c.stop(r.s.ms);
    CHECK(r.c.idle());
  }
}

static void limits(){
  for(uint32_t t:{100u,UINT32_MAX-4u,UINT32_MAX-150u}){
    Rig r;
    r.s.ms=t;
    CHECK(r.c.start(r.s,Wheel,11));
    r.run(1100);
    CHECK(r.c.start(r.s,Loader,12));
    r.run(13907);
    CHECK(r.c.axis(Wheel).remaining(r.s.ms)==1);
    r.step();
    CHECK(!r.c.axis(Wheel).id && r.c.axis(Wheel).delta==45000);
    CHECK(r.c.axis(Loader).id==12 && r.c.axis(Loader).remaining(r.s.ms)==1100);
    r.run(1100);
    CHECK(r.c.idle() && !r.c.locked && r.c.axis(Loader).delta==-30000);
    r.why("LIMIT");
    r.s.ms=t;
    CHECK(r.c.start(r.s,ServoPull,15));
    r.run(800);
    CHECK(r.c.idle());
    r.why("DONE");
  }
}

static void protections(){
  for(unsigned i=0;i<Invalid;i++){
    Rig link;
    CHECK(link.c.start(link.s,i,5));
    if(i<ServoPull)CHECK(link.c.start(link.s,1-i,6));
    link.run(219,3,7^(1u<<(i<ServoPull?i:ServoPull)));
    CHECK(!link.c.idle() && !link.c.keep(link.s.ms,18));
    link.step(3,0);
    link.fault("LINK");
    for(int type=0;type<5;type++){
      Rig r;
      CHECK(r.c.start(r.s,i,5));
      r.run(20);
      if(type==0)r.s.usb=false;
      if(type==1)r.s.faultHigh=false;
      if(type==2)r.s.encOK=false;
      if(type==3)r.s.mv=7099;
      if(type==4)r.s.mv=8401;
      r.step();
      const char *reason[]={"USB","DRIVER","ENCODER","POWER","POWER"};
      r.fault(reason[type]);
      CHECK(!r.c.start(r.s,i,7));
    }
    Rig gap;
    CHECK(gap.c.start(gap.s,i,5));
    gap.s.ms+=46;
    gap.c.tick(gap.s);
    gap.fault("DELAY");
    if(i>=ServoPull)continue;
    Rig stalled;
    CHECK(stalled.c.start(stalled.s,i,5) && stalled.c.start(stalled.s,1-i,6));
    stalled.run(127,3^(1u<<i));
    CHECK(!stalled.c.idle());
    stalled.step(3^(1u<<i));
    stalled.fault(i==Wheel?"WSTALL":"LSTALL");
    Rig unstable;
    CHECK(unstable.c.start(unstable.s,i,5));
    unstable.s.ticks[i]++;
    unstable.step();
    unstable.fault("UNSTABLE");
    Rig overflow;
    overflow.s.ticks[i]=INT_MIN;
    CHECK(overflow.c.start(overflow.s,i,5));
    overflow.run(8,0);
    overflow.s.ticks[i]=INT_MAX;
    overflow.step(0);
    overflow.fault("ENCODER");
  }
  for(int mv:{7100,8400}){
    Rig r;
    r.s.mv=mv;
    CHECK(r.c.ready(r.s));
  }
}

int main(){
  packets(); positions(); interlocks(); axes(); limits(); protections();
  std::puts("PASS V22B100L80 synthetic USB packets, P/H/R/C pulse widths, legacy S rejection, replay and freshness, DC independence, signed coast counts, servo exclusion, timeouts, wrap, stalls, fault handling.");
}

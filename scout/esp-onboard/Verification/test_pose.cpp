// C++17 replay of synthetic IMU streams. No MCU or serial device required.
#include "LocalPose.h"
#include "LocalPhase.h"
#include <assert.h>
#include <initializer_list>
#include <stdio.h>
#include <string.h>

using namespace Onboard;
static bool eq(const char* a,const char* b){return strcmp(a,b)==0;}
static bool closeTo(float a,float b){return fabsf(a-b)<.03f;}

struct Replay {
  LocalPose p;
  uint64_t t=0;
  float y=1,z=0;
  void gravity(float pitch){
    const float rad=pitch*.01745329252f;
    y=cosf(rad);z=sinf(rad);
  }
  void feed(int n,float gx=0,float gy=0,float gz=0,bool idle=true){
    for(int i=0;i<n;++i){
      t+=2500u;
      p.sample(uint32_t(t),uint32_t(t/1000),0,y,z,gx,gy,gz,idle);
    }
  }
  void zero(){
    feed(810);
    assert(p.canForward && !p.headingValid && p.calibrate());
    assert(!p.calibrate() && p.calibrating && p.remaining==3);
    feed(1200);
    assert(p.calibrating && p.remaining>0 && !p.headingValid);
    feed(1);
    assert(p.headingValid && closeTo(p.heading,0) && !p.calibrating && p.still);
  }
  void pitch(float deg){
    feed(400,-deg,0,0,false);
    feed(1,0,0,0,false);
  }
};

static void testPose(){
  for(int sign:{-1,1}){
    for(float a:{0.f,20.f,45.f,84.9f,84.999f,85.f,89.f,90.f}){
      Replay r;
      r.gravity(sign*a);
      r.feed(810);
      assert(r.p.elevationValid && closeTo(r.p.elevation,a));
      assert(r.p.canForward==(a<85.f));
      assert(eq(r.p.status,a<85.f?"SET ZERO":"VERTICAL"));
    }
    Replay r;
    r.zero();
    r.feed(400,0,-45,0,false);r.feed(1,0,0,0,false);
    assert(closeTo(r.p.heading,45));
    r.pitch(sign*10.f);
    assert(closeTo(r.p.heading,45) && closeTo(r.p.elevation,10));
    r.pitch(-sign*12.f);
    assert(closeTo(r.p.heading,45)); // Near horizontal retains the prior end.
    r.pitch(-sign*4.f);
    assert(closeTo(r.p.heading,-135) && closeTo(r.p.elevation,6));
    r.pitch(-sign*80.f);
    assert(!r.p.headingValid && eq(r.p.status,"VERTICAL"));
    r.pitch(sign*8.f);
    assert(closeTo(r.p.heading,-135) && closeTo(r.p.elevation,78));
  }
  Replay a;
  a.feed(810);
  assert(a.p.calibrate());
  a.feed(850);
  a.feed(1,0,0,0,false);
  assert(a.p.calibrating && a.p.remaining==3);
  a.feed(400);
  assert(a.p.remaining>2.f && a.p.remaining<3.f);
  assert(a.p.cancel() && !a.p.cancel() && !a.p.canForward && !a.p.headingValid);
  a.zero();
  assert(a.p.fresh(a.p.stamp+19u) && !a.p.fresh(a.p.stamp+20u));
  a.t+=21000u;
  a.feed(1);
  assert(!a.p.headingValid && !a.p.canForward && !a.p.calibrating);
  a.zero();
  a.feed(1,1900,0,0);
  assert(!a.p.elevationValid && !a.p.headingValid);
  a.zero();
  a.feed(1,0,NAN,0);
  assert(!a.p.elevationValid && !a.p.headingValid);
  a.zero();
  a.p.sample(uint32_t(a.t),uint32_t(a.t/1000),0,1,0,0,0,0,true);
  assert(!a.p.headingValid && !a.p.elevationValid);
  Replay b;
  b.t=(uint64_t(UINT32_MAX)-3100u)*1000u;
  b.zero();
  assert(b.p.fresh(b.p.stamp+5u));
}

struct MotionReplay {
  LocalPhase phase;
  uint32_t t=UINT32_MAX-500000;
  void feed(int n,float g=1,bool idle=true,float rate=0){
    for(int i=0;i<n;++i){
      t+=2500;
      phase.sample(t,0,g,0,0,rate,0,idle);
    }
  }
  bool is(const char* expected){
    return eq(phase.phase(true,false,false,false,0),expected);
  }
};

static void testPhase(){
  MotionReplay r;
  auto& p=r.phase;
  assert(r.is("UNKNOWN"));
  r.feed(150);
  assert(eq(p.motion(),"STILL") && r.is("REFERENCED"));
  assert(eq(p.phase(false,false,false,false,0),"AWAITING_LOCK"));
  assert(eq(p.phase(true,true,false,false,0),"WHEEL_ACTIVE"));
  assert(eq(p.phase(true,false,true,false,0),"LOADING"));
  assert(eq(p.phase(true,false,false,true,0),"LOAD_SEEN"));
  assert(eq(p.phase(true,false,false,false,80),"LOCKING"));
  r.feed(20,.1f,false);
  assert(r.is("MOVING")); // low force by itself is not evidence of a jump
  p.event(r.t,1);
  r.feed(14,.1f,false);
  assert(r.is("RELEASE_COMMAND"));
  r.feed(1,.1f,false);
  assert(r.is("AIRBORNE"));
  r.feed(12,1.f,false);
  assert(r.is("AIRBORNE"));
  r.feed(1,1.f,false);
  assert(r.is("LANDING_CANDIDATE"));
  r.feed(15,.1f,false);
  assert(r.is("AIRBORNE")); // bounce
  r.feed(1,2,false);
  assert(r.is("LANDING_CANDIDATE"));
  r.feed(140);
  assert(r.is("LANDING_CANDIDATE"));
  r.feed(1);
  assert(r.is("SETTLED"));
  r.feed(1,1,true,9);
  assert(r.is("MOVING"));
  assert(p.fresh(r.t+19999) && !p.fresh(r.t+20000));
  p.event(r.t,2);
  r.feed(401);
  assert(r.is("UNKNOWN"));
  r.feed(1);
  p.event(r.t,3);
  r.feed(1201,0);
  assert(r.is("UNKNOWN"));
  r.feed(1);
  p.event(r.t,4);
  r.feed(16,.1f);
  r.feed(2385,1.f,false);
  assert(r.is("UNKNOWN"));
  r.feed(1);
  p.event(r.t,5);
  r.feed(20,.1f);
  p.event(r.t,6);
  assert(r.is("UNKNOWN"));
  r.feed(1);
  p.event(r.t,8);
  assert(r.is("UNKNOWN"));
  r.feed(1);
  p.event(r.t,9);
  r.feed(18,.1f);
  r.t+=21000;
  r.feed(1);
  assert(r.is("UNKNOWN") && eq(p.motion(),"UNKNOWN"));
  r.feed(25,.1f);
  assert(r.is("MOVING"));
  r.feed(1,NAN);
  assert(r.is("UNKNOWN"));
  r.feed(1);
  p.sample(r.t,0,1,0,0,0,0,true);
  assert(r.is("UNKNOWN"));
}
int main(){
  testPose();
  testPhase();
  puts("PASS relative pose, calibration, vertical, either end, phase, bouncing, expiry, gaps and clock wrap");
}

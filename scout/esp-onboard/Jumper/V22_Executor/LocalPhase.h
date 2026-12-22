#pragma once
#include <math.h>
#include <stdint.h>

// Passive display estimate only. A release event alone is not proof of
// liftoff, and an impact alone is not proof of settled contact.
namespace Onboard {
struct LocalPhase {
  bool fresh(uint32_t nowUs) const {return timed && nowUs-lastUs<20000u;}
  void invalidate(){
    timed=quiet=low=support=false;
    stage=None;
    motionState=Unknown;
  }

  // Event timestamp and sample timestamps use the same wrapping microsecond clock.
  void event(uint32_t us,uint32_t id){
    const uint32_t expected=lastId==UINT32_MAX ? 1u : lastId+1u;
    if(id==lastId)return;
    lastId=id;
    if(id!=expected || !fresh(us) || stage==Air || stage==Contact){
      invalidate();
      return;
    }
    releaseUs=us;
    stage=Released;
    low=support=false;
  }

  void sample(uint32_t us,float ax,float ay,float az,float gx,float gy,float gz,bool idle){
    const float g=sqrtf(ax*ax+ay*ay+az*az);
    const float rate=sqrtf(gx*gx+gy*gy+gz*gz);
    const uint32_t dt=us-lastUs;
    if((timed && (!dt || dt>20000u)) || !isfinite(g) || !isfinite(rate)){
      invalidate();
      return;
    }
    timed=true;
    lastUs=us;
    if(idle && fabsf(g-1.f)<=.10f && rate<=4.f){
      const float dx=ax-restX, dy=ay-restY, dz=az-restZ;
      if(!quiet || dx*dx+dy*dy+dz*dz>.055f*.055f){
        quiet=true;
        quietUs=us;
        restX=ax;restY=ay;restZ=az;
      }
      motionState=us-quietUs>=350000u?Still:Unconfirmed;
    }else{
      quiet=false;
      motionState=(fabsf(g-1.f)>.15f || rate>8.f)?Moving:Unconfirmed;
    }
    if(stage==Settled && motionState!=Still)stage=None;
    if(stage==None || stage==Settled)return;
    const uint32_t age=us-releaseUs;
    // Ignore queued pre-event samples and the ambiguous boundary millisecond.
    if(age>UINT32_MAX/2u || age<1000u)return;
    if((stage==Released && age>1000000u) || (stage==Air && age>3000000u)
       || age>6000000u){
      invalidate();
      return;
    }
    if(g<.35f){
      support=false;
      if(!low){low=true;lowUs=us;}
      if(us-lowUs>=35000u)stage=Air;  // Includes a bounce before rest.
      return;
    }
    low=false;
    if(stage==Air){
      if(g<.75f)support=false;
      else {
        if(!support){support=true;supportUs=us;}
        if(g>=1.8f || us-supportUs>=30000u)stage=Contact;
      }
    }
    if(stage==Contact && motionState==Still)stage=Settled;
  }

  const char* motion() const {
    switch(motionState){
      case Still:return "STILL";
      case Moving:return "MOVING";
      case Unconfirmed:return "UNCONFIRMED";
      default:return "UNKNOWN";
    }
  }
  // Caller gates stale/missing data and board faults using its own clock/status.
  const char* phase(bool referenced,bool wheel,bool load,bool seen,uint16_t servo) const {
    if(!timed)return "UNKNOWN";
    if(load)return "LOADING";
    if(wheel)return "WHEEL_ACTIVE";
    switch(servo){
      case 80:return "LOCKING";
      case 90:return "CENTERING";
      case 170:return "PULLING";
      case 0:case 110:break;
      default:return "UNKNOWN";
    }
    if(!seen){
      if(stage==Released)return "RELEASE_COMMAND";
      if(stage==Air)return "AIRBORNE";
      if(stage==Contact)return "LANDING_CANDIDATE";
      if(stage==Settled && !servo && motionState==Still)return "SETTLED";
    }
    if(servo==110)return "RELEASE_COMMAND";
    if(motionState==Moving)return "MOVING";
    if(!referenced)return "AWAITING_LOCK";
    return seen?"LOAD_SEEN":"REFERENCED";
  }
private:
  enum Stage:uint8_t{None,Released,Air,Contact,Settled};
  enum Motion:uint8_t{Unknown,Unconfirmed,Moving,Still};
  Stage stage=None;
  Motion motionState=Unknown;
  uint32_t lastUs=0,lastId=0,releaseUs=0,quietUs=0,lowUs=0,supportUs=0;
  bool timed=false,quiet=false,low=false,support=false;
  float restX=0,restY=0,restZ=0;
};
} // namespace Onboard

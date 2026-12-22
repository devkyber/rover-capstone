#pragma once
#include "Attitude.h"

// Passive, sample-clocked head direction. A static device establishes gravity
// and gyro bias first. Operator calibration then defines relative forward.
namespace Onboard {
struct LocalPose {
  bool headingValid=false, elevationValid=false, canForward=false;
  bool still=false, calibrating=false;
  float heading=0, elevation=0, remaining=0;
  const char* status="OFFLINE";
  uint32_t stamp=0;

  bool fresh(uint32_t nowMs) const { return timed && nowMs-stamp<20u; }

  void invalidate(){
    estimate.invalidate();
    resetReference();
    timed=false;
    status="DISTURBED";
  }

  // Caller checks fresh(nowMs) when handling an operator request.
  bool calibrate(){
    if(!canForward || calibrating || !timed)return false;
    hasZero=false;
    headingValid=canForward=false;
    calibrating=true;
    clearWindow();
    status="CALIBRATING";
    return true;
  }

  bool cancel(){
    if(!calibrating)return false;
    estimate=Pose::Estimate{};
    resetReference();
    timed=false;
    status="CALIBRATING";
    return true;
  }

  void sample(uint32_t us,uint32_t ms,float ax,float ay,float az,
              float gx,float gy,float gz,bool idle){
    const uint32_t dt=us-lastUs;
    if(timed && (!dt || dt>Pose::Estimate::MAX_GAP_US || ms-stamp>21u)){
      invalidate();
      if(!dt)return;
    }
    stamp=ms;
    lastUs=us;
    timed=true;
    estimate.sample(us,{ax,ay,az},{gx,gy,gz},idle);
    status=estimate.status();
    if(!estimate.aligned){
      resetReference();
      return;
    }
    const auto up=estimate.up, ref=estimate.ref;
    if(!(fabsf(up.norm2()-1.f)<.02f && fabsf(ref.norm2()-1.f)<.02f &&
         fabsf(up.dot(ref))<.002f)){
      invalidate();
      return;
    }
    still=estimate.still && idle;
    // Both ends of the body Z axis can point up. Ignore jitter within 3°
    // of horizontal, adopting the first clear end after a flat calibration.
    if(fabsf(up.z)>=.052335956f){
      endSign=up.z>0?1:-1;
      if(hasZero && !zeroSign)zeroSign=endSign;
    }
    elevation=atan2f(fabsf(up.z),sqrtf(up.x*up.x+up.y*up.y))*degrees;
    if(fabsf(elevation-85.f)<.00005f)elevation=85.f;
    elevationValid=true;
    const bool vertical=elevation>=85.f;
    const float right=ref.cross(up).z;
    const float forward=ref.z;
    headingValid=canForward=false;
    if(calibrating){
      if(!still || vertical)clearWindow();
      else {
        if(!collecting){startUs=us; collecting=true;}
        const float inv=1.f/sqrtf(right*right+forward*forward);
        sumSin+=right*inv;
        sumCos+=forward*inv;
        const uint32_t elapsed=us-startUs;
        if(elapsed<3000000u)remaining=(3000000u-elapsed)*1e-6f;
        else if(sumSin*sumSin+sumCos*sumCos<1e-12f)clearWindow();
        else {
          zero=atan2f(sumSin,sumCos)*degrees;
          zeroSign=endSign;
          hasZero=true;
          calibrating=false;
          remaining=0;
        }
      }
      if(calibrating){status="CALIBRATING";return;}
    }
    if(vertical){status="VERTICAL";return;}
    canForward=still;
    if(!hasZero){status="SET ZERO";return;}
    heading=atan2f(right,forward)*degrees-zero+(zeroSign==endSign?0.f:180.f);
    while(heading>=180.f)heading-=360.f;
    while(heading< -180.f)heading+=360.f;
    headingValid=true;
    status=still?"STEADY":"TRACKING";
  }

private:
  Pose::Estimate estimate{};
  static constexpr float degrees=57.295779513f;
  bool timed=false, hasZero=false, collecting=false;
  uint32_t lastUs=0, startUs=0;
  int8_t zeroSign=0, endSign=0;
  float zero=0, sumSin=0, sumCos=0;
  void clearWindow(){
    sumSin=sumCos=0;
    collecting=false;
    remaining=3;
  }
  void resetReference(){
    hasZero=collecting=still=calibrating=canForward=headingValid=elevationValid=false;
    endSign=zeroSign=0;
    heading=elevation=remaining=0;
  }
};
} // namespace Onboard

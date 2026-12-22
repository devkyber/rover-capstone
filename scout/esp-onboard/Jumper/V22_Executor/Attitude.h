#pragma once
#include <math.h>
#include <stdint.h>

// World up and a horizontal reference axis, expressed in IMU coordinates.
// This is passive telemetry: it never commands any actuator or changes interlocks.
namespace Pose {
struct Vec {
  float x=0,y=0,z=0;
  Vec operator+(Vec b)const{return {x+b.x,y+b.y,z+b.z};}
  Vec operator-(Vec b)const{return {x-b.x,y-b.y,z-b.z};}
  Vec operator*(float s)const{return {x*s,y*s,z*s};}
  float dot(Vec b)const{return x*b.x+y*b.y+z*b.z;}
  Vec cross(Vec b)const{return {y*b.z-z*b.y,z*b.x-x*b.z,x*b.y-y*b.x};}
  float norm2()const{return dot(*this);}
  Vec unit()const{return *this*(1.0f/sqrtf(norm2()));}
};
struct Estimate {
  // Only integrate complete, fresh IMU samples, never Jetson packet timestamps.
  static constexpr uint32_t MAX_GAP_US=20000, ALIGN_US=2000000, STILL_US=550000;
  static constexpr float RAD_PER_DEG=0.01745329252f;
  static constexpr float MAX_STILL_DIFF2=0.055f*0.055f;
  Vec up{0,0,1}, ref{1,0,0}, bias{}, previousRate{};
  uint32_t epoch=1;
  bool aligned=false, still=false;
  const char* status()const{
    return aligned?(still?"STEADY":"TRACKING"):(disturbed?"DISTURBED":"CALIBRATING");
  }
  void invalidate(){
    if(aligned)++epoch;
    aligned=still=wasQuiet=timed=false; disturbed=true; n=0;
    up={0,0,1}; ref={1,0,0};
  }
  void sample(uint32_t t, Vec a,Vec g,bool idle){
    const uint32_t elapsed=t-last;
    if(timed && elapsed>MAX_GAP_US)invalidate();
    const float aa=a.norm2();
    // Zero specific force in flight and large landing forces are valid data.
    // Neither gives gravity, but a continuous, unclipped gyro still gives rotation.
    if(!isfinite(aa) || !(fabsf(g.x)<1900 && fabsf(g.y)<1900 && fabsf(g.z)<1900)){
      invalidate();return;
    }
    last=t; timed=true;
    const bool nearG=aa>0.94f*0.94f && aa<1.06f*1.06f;
    if(!aligned){
      if(!idle || !nearG || g.norm2()>9.0f){n=0;return;}
      if(!n || (a-meanA).norm2()>MAX_STILL_DIFF2 || (g-meanG).norm2()>1.0f){
        n=1; since=t;meanA=a;meanG=g;return;
      }
      const float k=1.f/float(++n);
      meanA=meanA+(a-meanA)*k;meanG=meanG+(g-meanG)*k;
      if(t-since<ALIGN_US || n<200)return;
      up=meanA.unit();
      const Vec seed=fabsf(up.x)<0.8f?Vec{1,0,0}:Vec{0,1,0};
      ref=(seed-up*seed.dot(up)).unit();
      bias=meanG;
      previousRate=g-bias;
      aligned=still=wasQuiet=true;disturbed=false;
      quietA=meanA;quietSince=t;
      return;
    }
    const float dt=elapsed*1.e-6f;
    const Vec rate=g-bias;
    const Vec delta=(previousRate+rate)*(-0.5f*RAD_PER_DEG*dt);
    previousRate=rate;
    // Inverse rotation of the inertial axes as the body turns.
    const float theta=sqrtf(delta.norm2());
    const float s=theta>0.001f?sinf(theta)/theta:1.f;
    const float c=theta>0.001f?(1.f-cosf(theta))/(theta*theta):0.5f;
    auto rotate=[&](Vec v){
      Vec w=delta.cross(v);
      return v+w*s+delta.cross(w)*c;
    };
    up=rotate(up).unit();
    ref=rotate(ref);
    // Wait for a full quiet interval with a stable acceleration vector.
    // A brief 1 g reading during a bounce is insufficient, even at low rates.
    const bool quiet=idle && nearG && rate.norm2()<0.55f*0.55f;
    if(!quiet || !wasQuiet || (a-quietA).norm2()>MAX_STILL_DIFF2){
      quietSince=t;quietA=a;still=false;
    }else if(t-quietSince>=STILL_US)still=true;
    wasQuiet=quiet;
    if(still){
      const Vec measured=a.unit();
      if(up.dot(measured)<0.97f){invalidate();return;}
      const Vec corrected=(up+(measured-up)*(dt/(0.16f+dt))).unit();
      // Shortest rotation from predicted up to observed up. No yaw correction.
      const Vec k=up.cross(corrected);
      const Vec d=k.cross(ref);
      ref=ref+d+k.cross(d)*(1.f/(1.f+up.dot(corrected)));
      up=corrected;
    }
    ref=(ref-up*ref.dot(up)).unit();
  }
private:
  Vec meanA{},meanG{},quietA{};
  uint32_t n=0,since=0,quietSince=0,last=0;
  bool timed=false,disturbed=false,wasQuiet=false;
};
} // namespace Pose

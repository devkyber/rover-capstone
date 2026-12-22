#pragma once
#include <stdint.h>

namespace Bench {
enum Channel : unsigned { Wheel, Loader, ServoPull, ServoLock, ServoRelease, ServoCenter, Invalid };
// Shared positions and pulse widths for both modes at 50 Hz.
// These are commands; the three-pin servo has no position feedback.
struct ServoPose { unsigned angle, widthUs; };
constexpr ServoPose pose(unsigned channel){
  switch(channel){
    case ServoPull: return {170,2296};
    case ServoLock: return {80,1368};
    case ServoRelease: return {110,1678};
    case ServoCenter: return {90,1472}; // Same nominal 90° pulse as the original V22 bench firmware.
    default: return {0,0};
  }
}
constexpr uint32_t MOTOR_MS=15000, SERVO_MS=800, COAST_MS=150;
constexpr uint32_t LINK_MS=220, STALL_MS=120, WAKE_MS=8;
constexpr int DUTY_PERCENT=100; // Manual wheel and loader only
struct Input {
  uint32_t ms;
  int mv;
  int ticks[2];
  bool usb, faultHigh, encOK;
  bool remote=false;  // Set only for an authenticated session without a USB signal.
};
struct Run {
  uint32_t id=0, began=0, beat=0;
  void begin(uint32_t commandId, uint32_t now){
    id=commandId; began=beat=now;
  }
};
struct Motor : Run {
  bool running=false, coasting=false;
  uint32_t progress=0, released=0;
  int origin=0, delta=0, best=0;
  void start(uint32_t commandId, uint32_t now, int count){
    begin(commandId,now);
    running=coasting=false;
    origin=count; delta=best=0;
  }
  void stop(uint32_t now){
    if(!id)return;
    coasting=running; released=now;
    id=0; running=false;
  }
  uint32_t remaining(uint32_t now)const{
    if(!id)return 0;
    if(!running)return MOTOR_MS;
    return now-began<MOTOR_MS ? MOTOR_MS-(now-began) : 0;
  }
  bool measure(int count){
    const int64_t distance=int64_t(count)-origin;
    if(distance < -150000 || distance > 150000)return false;
    delta=int(distance); return true;
  }
};
class Control {
  Motor dc[2];
  Run pulse;
  ServoPose requested{};
  uint32_t lastSeen=0;
  uint32_t recent[32]={};
  unsigned next=0;

  static const char* bad(const Input &s){
    if(s.usb==s.remote)return "USB";
    if(s.mv<7100 || s.mv>8400)return "POWER";
    if(!s.faultHigh)return "DRIVER";
    if(!s.encOK)return "ENCODER";
    return nullptr;
  }
  void halt(uint32_t now){
    for(auto &m:dc)m.stop(now);
    pulse.id=0;
  }
public:
  const char* reason="IDLE";
  bool locked=false;
  bool enabled()const{return dc[0].id || dc[1].id;}
  bool idle()const{return !enabled() && !pulse.id;}
  const char* problem(const Input &s)const{return locked?reason:bad(s);}
  bool ready(const Input &s)const{return !locked && !bad(s);}
  const Motor& axis(unsigned index)const{return dc[index];}
  uint32_t servoId()const{return pulse.id;}
  ServoPose servoPose()const{return pulse.id ? requested:ServoPose{};}

  bool start(const Input &s,unsigned channel,uint32_t id){
    if(!id || channel>=Invalid || pulse.id || !ready(s))return false;
    const bool isServo=channel>=ServoPull;
    if(isServo ? enabled() || !pose(channel).widthUs : dc[channel].id!=0)return false;
    for(uint32_t old:recent)if(old==id)return false;
    if(dc[0].id==id || dc[1].id==id)return false;
    recent[next]=id; next=(next+1)%32;
    if(idle())lastSeen=s.ms;
    if(isServo){
      requested=pose(channel);
      pulse.begin(id,s.ms); reason="SERVO";
    }else{
      dc[channel].start(id,s.ms,s.ticks[channel]); reason="RUN";
    }
    return true;
  }
  // Called once the all-low DRV8833 startup settling period has ended.
  void awake(uint32_t now){
    for(auto &m:dc)if(m.id && !m.running)m.began=now;
  }
  void stopOne(uint32_t now,unsigned channel){
    if(channel>=ServoPull || !dc[channel].id)return;
    dc[channel].stop(now);
    if(idle() && !locked)reason="STOP";
  }
  void stop(uint32_t now){
    halt(now); locked=false; reason="STOP";
  }
  void fail(uint32_t now,const char* why){
    halt(now); locked=true; reason=why;
  }
  bool keep(uint32_t now,uint32_t id){
    if(!id)return false;
    Run *run=pulse.id==id ? &pulse : nullptr;
    for(auto &m:dc)if(m.id==id)run=&m;
    if(!run || now-run->beat>=LINK_MS)return false;
    run->beat=now; return true;
  }
  void tick(const Input &s){
    for(unsigned i=0;i<2;i++){
      Motor &m=dc[i];
      if(m.coasting){
        if(s.ms-m.released>COAST_MS || !s.encOK || !m.measure(s.ticks[i]))m.coasting=false;
      }
    }
    if(idle())return;
    if(const char* why=bad(s)){fail(s.ms,why);return;}
    if(s.ms-lastSeen>45){fail(s.ms,"DELAY");return;}
    lastSeen=s.ms;
    if(pulse.id){
      if(s.ms-pulse.beat>=LINK_MS){fail(s.ms,"LINK");return;}
      if(s.ms-pulse.began>=SERVO_MS){pulse.id=0; reason="DONE";}
      return;
    }
    for(unsigned i=0;i<2;i++){
      Motor &m=dc[i];
      if(!m.id)continue;
      if(s.ms-m.beat>=LINK_MS){fail(s.ms,"LINK");return;}
      if(!m.running){
        if(s.ticks[i]!=m.origin){fail(s.ms,"UNSTABLE");return;}
        if(s.ms-m.began>=WAKE_MS){
          m.running=true; m.began=m.progress=s.ms;
        }
        continue;
      }
      if(!m.measure(s.ticks[i])){fail(s.ms,"ENCODER");return;}
      const int count=m.delta<0 ? -m.delta : m.delta;
      if(count>m.best){m.best=count; m.progress=s.ms;}
      if(s.ms-m.progress>=STALL_MS){fail(s.ms,i==Wheel?"WSTALL":"LSTALL");return;}
      if(s.ms-m.began>=MOTOR_MS){
        m.stop(s.ms);
        if(idle())reason="LIMIT";
      }
    }
  }
};
} // namespace Bench

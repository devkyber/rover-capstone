#pragma once
#include "Pins.h"
#include "Travel.h"
#include "LocalPose.h"
#include "LocalPhase.h"
#include "LocalFlight.h"

// One sampling task owns SPI. Wi-Fi/USB never read the IMU, wait for the
// next sensor sample or hold the model mutex during encoding or transmission.
#if defined(ARDUINO_ARCH_ESP32)
#include <freertos/FreeRTOS.h>
#include <freertos/semphr.h>
#endif

namespace Onboard {
#if defined(ARDUINO_ARCH_ESP32)
static SemaphoreHandle_t mutex=nullptr;
struct Guard {
  Guard(){if(mutex)xSemaphoreTake(mutex,portMAX_DELAY);}
  ~Guard(){if(mutex)xSemaphoreGive(mutex);}
};
#else
// Host tests advance the sensor clock explicitly.
struct Guard {Guard(){}};
#endif
struct Snapshot {
  uint32_t ms=0,boot=0;
  Board::Frame reading{};
  bool fresh=false,gap=true,still=false,can=false;
  bool hasAz=false,hasEl=false,cal=false,hasMM=false,hasJ=false;
  double az=0,el=0,left=0,mm=0,j=0;
  const char *status="OFFLINE",*phase="UNKNOWN",*motion="UNKNOWN",*prediction="";
  Prediction current{},last{};
  unsigned historyCount=0;
};

struct Engine {
  LocalPose pose;
  LocalPhase phase;
  LocalFlight flight;
  Board::Frame reading{};
  uint32_t boot=0,lastCheck=0,prevUs=0;
  bool healthy=false,haveFrame=false,gap=true,worker=false;
  bool idle=true,referenced=false,seen=false;
  int64_t net=0;

  // These accessors run with Guard held. Only the control loop owns Reference.
  void observe(const Bench::Input& s,const Measure::Reference& ref,const Bench::Control& ctrl){
    idle=ctrl.idle();
    referenced=s.encOK && ref.valid;
    seen=ref.loadSeen;
    net=referenced ? ref.net() : 0;
  }
  bool fresh() const {
    return healthy && haveFrame && millis()-reading.ms<20u;
  }
  void estimate(){
    const bool angles=fresh() && pose.headingValid && pose.elevationValid;
    flight.sample(reading.ms,referenced,net,seen,angles,pose.heading,pose.elevation);
  }
  void pollIMU(){
    Guard lock;
    const uint32_t now=millis();
    if(now-lastCheck>=100u){
      healthy=Board::imuOK();
      lastCheck=now;
    }
    uint8_t raw[12];
    if(healthy && Board::readFrame(reading,raw)){
      uint32_t stamp=micros();
      const auto &r=reading;
      gap=!haveFrame || !uint32_t(stamp-prevUs) || stamp-prevUs>20000u;
      haveFrame=true;prevUs=stamp;
      pose.sample(stamp,r.ms,r.x,r.y,r.z,r.gx,r.gy,r.gz,idle);
      phase.sample(stamp,r.x,r.y,r.z,r.gx,r.gy,r.gz,idle);
      estimate();
    }else if(haveFrame && !fresh()){
      haveFrame=false;gap=true;
      pose.invalidate();phase.invalidate();estimate();
    }
  }
  bool calibration(bool cancel){
    Guard lock;
    if(!idle || !fresh() || !(cancel ? pose.cancel() : pose.calibrate()))return false;
    flight.resetOrigin();
    estimate();
    return true;
  }
  void record(const Measure::Jump &jump){
    // Called inside a single release transaction, before the next IMU frame.
    if(!fresh())flight.sample(jump.ms,false,0,false,false,0,0);
    phase.event(micros(),jump.id);
    flight.event(jump.id,jump.ms,jump.valid,jump.counts);
  }
  void copy(Snapshot &out,const Bench::Input& s,const Measure::Reference& ref,
            const Bench::Control& ctrl,int history){
    Guard lock;
    observe(s,ref,ctrl);
    estimate(); // reflect same-tick changes to the encoder and reference
    out.ms=reading.ms;out.boot=boot;out.reading=reading;
    out.fresh=fresh();out.gap=gap || !out.fresh;
    out.status=out.fresh?pose.status:"NO IMU";
    out.hasAz=out.fresh && pose.headingValid;
    out.hasEl=out.fresh && pose.elevationValid;
    out.az=pose.heading;out.el=pose.elevation;
    out.still=out.fresh && pose.still && idle;
    out.can=out.fresh && pose.canForward && idle;
    out.cal=out.fresh && pose.calibrating;out.left=pose.remaining;
    out.phase=ctrl.locked?"FAULT":!out.fresh?"UNKNOWN":
      phase.phase(referenced,ctrl.axis(Bench::Wheel).id!=0,ctrl.axis(Bench::Loader).id!=0,seen,ctrl.servoPose().angle);
    out.motion=out.fresh?phase.motion():"UNKNOWN";
    out.hasMM=flight.mmValid;out.hasJ=flight.jValid;
    out.mm=flight.mm;out.j=flight.j;out.prediction=flight.status;
    out.historyCount=flight.historySize();
    const auto *p=history<0?&flight.current:flight.previous(unsigned(history));
    if(p && p->valid)out.current=*p;
    else out.current.valid=false;
    if(const auto *last=flight.latest())out.last=*last;
    else out.last.valid=false;
  }
};
static Engine engine;
#if defined(ARDUINO_ARCH_ESP32)
inline void samplingTask(void*){
  for(;;){
    engine.pollIMU();
    vTaskDelay(1); // one RTOS tick, separate from the communication loop
  }
}
#endif
inline bool start(bool ok){
  engine.boot=esp_random()|1;
  engine.healthy=ok;
#if defined(ARDUINO_ARCH_ESP32)
  mutex=xSemaphoreCreateMutex();
  if(!mutex)return false;
  engine.worker=xTaskCreatePinnedToCore(samplingTask,"v22_imu",6144,nullptr,3,nullptr,1)==pdPASS;
#else
  engine.worker=true;
#endif
  return engine.worker;
}
} // namespace Onboard

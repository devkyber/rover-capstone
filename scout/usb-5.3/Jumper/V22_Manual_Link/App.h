#pragma once
#include "Pins.h"
#include "Travel.h"
#include "Attitude.h"
#include "EncoderReadback.h"
#include "RadioLink.h"
namespace App {
using namespace Board;
using namespace Bench;
Control ctrl;
Radio::Link radio;
Measure::Reference reference;
bool loaderValid=false;
uint32_t radioId=0x80000000u;
bool linked=false;
uint32_t lastIMU=0;
Input state{};
Frame frame{};
Pose::Estimate attitude;
bool encoder=false,sensor=false,guardOK=false;
uint32_t session=0,lastADC=0,lastReport=0,loopMark=0;
bool busy=false;
void watchdog(void*){
  while(true){
    if(__atomic_load_n(&busy,__ATOMIC_ACQUIRE)){
      uint32_t last=__atomic_load_n(&loopMark,__ATOMIC_ACQUIRE);
      if(millis()-last>60 && __atomic_load_n(&busy,__ATOMIC_ACQUIRE)){
        gpio_set_level(GPIO_NUM_8,0); esp_restart();
      }
    }
    vTaskDelay(pdMS_TO_TICKS(5));
  }
}
void sample(){
  uint32_t t=millis();
  if(t-lastADC>=5){
    state.mv=batteryMv(); lastADC=t;
  }
  state.usb=usb(); state.faultHigh=driverOK() && !faultIRQ;
  state.encOK=encoder && readTicks(state.ticks);
  EncDiag::sample();
  if(sensor && t-lastIMU>=100){sensor=imuOK();lastIMU=t;}
  if(sensor && readFrame(frame)){
    attitude.sample(micros(),{frame.x,frame.y,frame.z},{frame.gx,frame.gy,frame.gz},ctrl.idle());
  }else if(!sensor || (frame.ms && t-frame.ms>=20))attitude.invalidate();
  state.ms=millis();state.remote=false;
  reference.observe(state);
  if(!state.encOK)loaderValid=false;
}
void update(){
  __atomic_store_n(&loopMark,millis(),__ATOMIC_RELEASE);
  if(ctrl.idle()){
    if(watchDriver || driving[0] || driving[1] || pulseOn)park();
    __atomic_store_n(&busy,false,__ATOMIC_RELEASE);
    // A per-run encoder range fault can occur even if each individual
    // read succeeded. Do not publish a trusted total through that fault.
    if(ctrl.locked && !strcmp(ctrl.reason,"ENCODER"))reference.valid=loaderValid=false;
    return;
  }
  __atomic_store_n(&busy,true,__ATOMIC_RELEASE);
  if(!guardOK || !writeOutputs(ctrl,state.remote)){
    park(); ctrl.fail(millis(),faultIRQ || !driverOK() ? "DRIVER" : "IO");
    __atomic_store_n(&busy,false,__ATOMIC_RELEASE);
  }else if(driving[Loader]){
    // Only an actual successful output qualifies. A rejected start or STOP
    // during the wake interval cannot qualify a later release.
    reference.loadSeen=true;
  }
}
// Both USB and Wi-Fi enter here. Only the normal end of a live Lock
// pulse can set the offset. An ACK, STOP, cable edge or fault cannot.
void advanceControl(){
  const bool locking=pulseOn && ctrl.servoPose().angle==pose(ServoLock).angle;
  ctrl.tick(state);
  update();
  if(locking && ctrl.idle() && !strcmp(ctrl.reason,"DONE") &&
     guardOK && !faultIRQ && ctrl.ready(state) && healthy(state.remote)){
    reference.lockCompleted(state,ctrl);
  }
}
bool capable(){
  return usb() && pwm && guardOK && ctrl.ready(state) && !faultIRQ;
}
void countsText(char (&net)[24],char (&frozen)[24]){
  if(reference.valid && state.encOK)
    snprintf(net,sizeof(net),"%lld",static_cast<long long>(reference.net()));
  if(reference.jump.valid)
    snprintf(frozen,sizeof(frozen),"%lld",static_cast<long long>(reference.jump.counts));
}
void report(){
  const bool fresh=sensor && frame.ms && millis()-frame.ms<80 && imuOK();
  const auto &w=ctrl.axis(Wheel);
  const auto &l=ctrl.axis(Loader);
  // Time in ms, voltage in mV, relative x4 counts, acceleration in mg,
  // angular rates in 0.1 deg/s. Ignore fields 15..20 unless fresh=1.
  // Field 21 is the active servo command in degrees, or zero when PWM is off.
  // 22..27: raw, signed net, jump id, jump time, frozen net, loader seen.
  char net[24]="x",frozen[24]="x";
  countsText(net,frozen);
  Serial.printf("V22B100L80 %u %u %d %d %d %s %u %d %u %u %d %u %u %d %d %d %d %d %d %d %u"
    " %d %s %u %u %s %d\n",
    unsigned(session),unsigned(state.ms),state.mv,capable(),driverOK(),ctrl.reason,
    unsigned(w.id),w.delta,unsigned(w.remaining(state.ms)),
    unsigned(l.id),l.delta,unsigned(l.remaining(state.ms)),unsigned(ctrl.servoId()),
    fresh,int(roundf(frame.x*1000)),int(roundf(frame.y*1000)),int(roundf(frame.z*1000)),
    int(roundf(frame.gx*10)),int(roundf(frame.gy*10)),int(roundf(frame.gz*10)),
    ctrl.servoPose().angle,state.ticks[Loader],net,unsigned(reference.jump.id),
    unsigned(reference.jump.ms),frozen,reference.loadSeen);
}

bool remoteSession(){
  return radio.peer>=0 && radio.client.seq && radio.online() && !usbPresent();
}
bool readyJetson(){
  return state.remote && remoteSession() && pwm && guardOK && !faultIRQ && ctrl.ready(state);
}
const char *flag(bool v){return v?"true":"false";}
bool respond(bool ok){
  const auto &w=ctrl.axis(Wheel);
  const auto &l=ctrl.axis(Loader);
  const bool fresh=sensor && frame.ms && millis()-frame.ms<80;
  const char* problem=ctrl.problem(state);
  const char* why=problem?problem:(!pwm || !guardOK)?"IO":ctrl.reason;
  radio.client.stamp=millis();
  char segment[32]="null",total[32]="null";
  char net[24]="null",frozen[24]="null";
  countsText(net,frozen);
  if(state.encOK && loaderValid)snprintf(segment,sizeof(segment),"%.4f",Measure::mm(l.delta));
  if(reference.valid && state.encOK)snprintf(total,sizeof(total),"%.4f",reference.total());
  static char data[Radio::MAX_REPLY];
  const int size=snprintf(data,sizeof(data),
    "{\"api\":\"v22-manual\",\"seq\":%u,\"ms\":%u,\"ok\":%s,\"ready\":%s,"
    "\"reason\":\"%s\",\"battery_mv\":%d,\"driver_ok\":%s,\"enc_ok\":%s,"
    "\"wheel_on\":%s,\"load_on\":%s,\"wheel_counts\":%d,\"load_counts\":%d,"
    "\"wheel_raw\":%d,\"load_raw\":%d,\"wheel_left_ms\":%u,\"load_left_ms\":%u,"
    "\"servo_deg\":%u,\"imu_ok\":%s,\"imu_ms\":%u,"
    "\"accel_g\":[%.4f,%.4f,%.4f],\"gyro_dps\":[%.2f,%.2f,%.2f],"
    "\"compression_mm\":%s,\"total_compression_mm\":%s,"
    "\"load_total\":%s,\"jump_id\":%u,\"jump_ms\":%u,\"jump_counts\":%s,\"load_seen\":%s,"
    "\"att_state\":\"%s\",\"att_epoch\":%u,"
    "\"att_up\":[%.6f,%.6f,%.6f],\"att_ref\":[%.6f,%.6f,%.6f]}",
    unsigned(radio.client.seq),unsigned(radio.client.stamp),flag(ok),flag(readyJetson()),
    why,state.mv,flag(state.faultHigh),flag(state.encOK),flag(w.id),flag(l.id),w.delta,l.delta,
    state.ticks[Wheel],state.ticks[Loader],unsigned(w.remaining(state.ms)),unsigned(l.remaining(state.ms)),
    ctrl.servoPose().angle,flag(fresh),unsigned(frame.ms),
    frame.x,frame.y,frame.z,frame.gx,frame.gy,frame.gz,segment,total,
    net,unsigned(reference.jump.id),unsigned(reference.jump.ms),frozen,flag(reference.loadSeen),
    attitude.status(),unsigned(attitude.epoch),attitude.up.x,attitude.up.y,attitude.up.z,
    attitude.ref.x,attitude.ref.y,attitude.ref.z);
  return size>0 && size<int(sizeof(data)) && radio.reply(data);
}
void lost(){
  if(!ctrl.idle())ctrl.fail(millis(),"LINK");
  update();
  radio.disconnect();
  state.remote=false;
}
bool manualStart(Channel ch,uint32_t id){
  if(!ctrl.start(state,ch,id))return false;
  update();
  if(ctrl.locked)return false;
  if(ch==Loader)loaderValid=true;
  // The encoder and timestamp were sampled before the pulse. Commit them
  // only when the release output actually succeeded, on either link.
  if(ch==ServoRelease)reference.released(state.ms);
  return true;
}
void wireless(){
  using Radio::Op;
  if(ctrl.idle())radio.maintain();
  Op op{};
  if(!radio.poll(!ctrl.idle(),op)){lost();return;}
  state.remote=remoteSession();
  // Do not let a late heartbeat revive an expired command.
  advanceControl();
  if(op==Op::NONE)return;
  if(!state.remote || !remoteSession()){lost();return;}
  bool ok=true;
  switch(op){
    case Op::STATUS: break; // Never extends motion.
    case Op::PING:
      if(ctrl.axis(Wheel).id)ctrl.keep(state.ms,ctrl.axis(Wheel).id);
      if(ctrl.axis(Loader).id)ctrl.keep(state.ms,ctrl.axis(Loader).id);
      if(ctrl.servoId())ctrl.keep(state.ms,ctrl.servoId());
      break;
    case Op::STOP:
      ctrl.stop(state.ms);update();faultIRQ=false;
      state.faultHigh=driverOK();
      break;
    case Op::STOPW: case Op::STOPL:
      ctrl.stopOne(state.ms,op==Op::STOPW?Wheel:Loader);update();
      break;
    default:
      if(++radioId==0)++radioId;
      ok=readyJetson() && manualStart(Radio::channel(op),radioId);
      break;
  }
  if(!remoteSession() || !respond(ok))lost();
}

void command(const char* line){
  if(!usb() || state.remote)return;
  if(!strncmp(line,"V22_WIFI_",9)){
    bool write=::Run::storage && ctrl.idle() && !watchDriver &&
      !pulseOn && !digitalRead(sleepN) && state.mv>0 && state.mv<3000 && batteryMv()<3000 && usb();
    radio.store.command(line,write);return;
  }
  if(!strcmp(line,"STOP")){
    ctrl.stop(state.ms); update(); faultIRQ=false;
    state.faultHigh=driverOK();
    Serial.println("ACK 0 STOP"); return;
  }
  if(!strcmp(line,"STOPW") || !strcmp(line,"STOPL")){
    ctrl.stopOne(state.ms,line[4]=='W'?Wheel:Loader); update();
    Serial.printf("ACK 0 %s\n",line); return;
  }
  Packet p;
  const bool parsed=p.parse(line);
  const bool current=parsed && p.valid(session,state.ms) && state.usb;
  if(p.op=='K'){
    if(current)ctrl.keep(state.ms,p.id);
    return;
  }
  bool accepted=current && capable() && manualStart(p.channel(),p.id);
  Serial.printf("ACK %u %s\n",parsed?unsigned(p.id):0,accepted && !ctrl.locked?"OK":"REJECT");
}
char buf[320];
size_t n=0;
bool bad=false,cr=false;
void service(){
  for(int j=0;j<90 && Serial.available();j++){
    int ch=Serial.read();
    if(ch=='\n'){
      buf[n]=0;
      if(!bad && n)command(buf);
      else if(bad)Serial.println("ACK 0 REJECT");
      memset(buf,0,sizeof(buf));n=0; bad=cr=false; return;
    }
    if(cr || n+1>=sizeof(buf))bad=true;
    else if(ch=='\r')cr=true;
    else if(ch>=32 && ch<=126)buf[n++]=char(ch);
    else bad=true;
  }
}
void switchLink(){
  // Any cable edge (including a brief unplug) invalidates all outstanding commands.
  const uint32_t edge=cableEpoch;
  if(!ctrl.idle()){
    ctrl.fail(millis(),"USB");park();
  }
  __atomic_store_n(&busy,false,__ATOMIC_RELEASE);
  radio.stop();
  memset(buf,0,sizeof(buf));n=0;bad=cr=false;
  uint32_t next=esp_random()|1;
  session=next==session?(next^2U):next;
  linkEpoch=edge;
  linked=usb();
}
void begin(){
  safePins();
  attachInterrupt(digitalPinToInterrupt(vbus),onCableChange,CHANGE);
  Serial.setRxBufferSize(1024); Serial.setTxBufferSize(1024); Serial.begin(115200); Serial.setTxTimeoutMs(2);
  ::Run::storage=::Run::nv.begin("v22jet80",false);
  radio.store.load();
  EncDiag::beforeCounters();
  encoder=encodersStart();
  sensor=imuStart();
  initPWM();
  attachInterrupt(digitalPinToInterrupt(faultN),onFault,FALLING);
  guardOK=xTaskCreate(watchdog,"v22_guard",3072,nullptr,6,nullptr)==pdPASS;
  // The SOF monitor initially assumes a host. Sample it after IMU initialization.
  linkEpoch=cableEpoch;
  linked=usb();session=esp_random()|1;
  sample();
  // Manual firmware never reads or executes stored motion profiles.
}
void tick(){
  sample();
  if(cableEpoch!=linkEpoch || linked!=state.usb){
    switchLink();
    state.usb=usb();
  }
  if(usbPresent()){
    // Also treat SOF alone or a power-only cable as a veto on radio control.
    if(radio.active || radio.absentSince || radio.peer>=0){
      if(!ctrl.idle()){ctrl.fail(state.ms,"USB");update();}
      radio.stop();
    }
    advanceControl();
    if(state.usb && usb()){
      service();
      if(state.ms-lastReport>=50){lastReport=state.ms;report();}
      if(ctrl.idle())EncDiag::report(state,session);
    }
  }else wireless();
  delay(1);
}
} // namespace App

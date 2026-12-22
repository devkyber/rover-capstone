#pragma once
#include <Arduino.h>
#include <SPI.h>
#include <esp_system.h>
#include <driver/gpio.h>
#include <driver/usb_serial_jtag.h>
#include "Encoder.h"
#include <soc/gpio_reg.h>
#include "Control.h"
#include <esp_random.h>
namespace Board {
struct Frame {uint32_t ms; float x,y,z,gx,gy,gz;};
constexpr uint8_t sleepN=8, faultN=3, servo=36, vbus=35, adc=1;
constexpr uint8_t m1a=21, m1b=14, wA=41, wB=44;
constexpr uint8_t wheelEncA=2, wheelEncB=37, encA=12, encB=13, cs=43, clk=38, miso=40, mosi=39;
constexpr uint8_t drive[]={sleepN,m1a,m1b,wA,wB,servo};
const SPISettings bus(1000000,MSBFIRST,SPI_MODE3);
// A VBUS edge is retained even if the cable bounces between samples.
volatile uint32_t cableEpoch=0;
uint32_t linkEpoch=0;
bool usb(){return digitalRead(vbus) && usb_serial_jtag_is_connected() && cableEpoch==linkEpoch;}
bool usbPresent(){return digitalRead(vbus) || usb_serial_jtag_is_connected() || cableEpoch!=linkEpoch;}
bool driverOK(){return digitalRead(faultN);}
int batteryMv(){
  uint32_t sum=0;
  for(int i=0;i<4;i++)sum+=analogReadMilliVolts(adc);
  return int((sum*133+66)/132);
}
void low(uint8_t p){
  gpio_set_level((gpio_num_t)p,0);pinMode(p,OUTPUT);digitalWrite(p,LOW);
}
void safePins(){
  for(uint8_t p:drive)low(p); // sleep first
  gpio_set_level((gpio_num_t)cs,1);pinMode(cs,OUTPUT);digitalWrite(cs,HIGH);
  pinMode(faultN,INPUT);pinMode(vbus,INPUT);
}
void wr(uint8_t reg,uint8_t val) {
  SPI.beginTransaction(bus);digitalWrite(cs,LOW);
  SPI.transfer(reg & 0x7f);SPI.transfer(val);
  digitalWrite(cs,HIGH);SPI.endTransaction();
}
void rdN(uint8_t reg,uint8_t *data,size_t count) {
  SPI.beginTransaction(bus);digitalWrite(cs,LOW);
  SPI.transfer(reg|0x80);
  for(size_t i=0;i<count;i++)data[i]=SPI.transfer(0);
  digitalWrite(cs,HIGH);SPI.endTransaction();
}
uint8_t rd(uint8_t reg){uint8_t n;rdN(reg,&n,1);return n;}
int16_t wordLE(const uint8_t *p){return (int16_t)(p[0]|(p[1]<<8));}

bool imuOK(){
  return rd(0x0f)==0x6c && rd(0x12)==0x44 && rd(0x10)==0x64 && rd(0x11)==0x6c;
}
bool imuStart(){
  SPI.begin(clk,miso,mosi,-1);delay(50);
  if(rd(0x0f)!=0x6c)return false;
  wr(0x12,1);delay(25);
  if(rd(0x12)&1)return false;
  wr(0x12,0x44); // BDU, address auto-increment
  wr(0x10,0x64); // LSM6DSO32X 416 Hz, +/-32 g
  wr(0x11,0x6c); // 416 Hz, +/-2000 dps
  delay(120);
  return imuOK();
}
bool readFrame(Frame &s){
  const uint8_t status=rd(0x1e);
  if(status==0xff || (status&3)!=3)return false;
  uint8_t raw[12];rdN(0x22,raw,12);
  float gx=wordLE(raw)*0.07f,gy=wordLE(raw+2)*0.07f,gz=wordLE(raw+4)*0.07f;
  s={millis(),wordLE(raw+6)*0.000976f,wordLE(raw+8)*0.000976f,
      wordLE(raw+10)*0.000976f,gx,gy,gz};
  return true;
}
bool encodersStart(){
  return configure_encoder(counters[Bench::Wheel],wheelEncA,wheelEncB)==ESP_OK
      && configure_encoder(counters[Bench::Loader],encA,encB)==ESP_OK;
}
bool readTicks(int ticks[]){
  for(unsigned i=0;i<2;i++)
    if(!counters[i] || pcnt_unit_get_count(counters[i],&ticks[i])!=ESP_OK)return false;
  return true;
}

volatile bool watchDriver=false,faultIRQ=false;
void ARDUINO_ISR_ATTR onFault(){
  if(watchDriver){
    REG_WRITE(GPIO_OUT_W1TC_REG,1UL<<sleepN);
    faultIRQ=true;
  }
}
void ARDUINO_ISR_ATTR onCableChange(){
  cableEpoch=cableEpoch+1;
  REG_WRITE(GPIO_OUT_W1TC_REG,1UL<<sleepN);
  if(watchDriver)faultIRQ=true;
}

constexpr uint8_t motorPin[]={wA,m1a};
constexpr uint32_t DC_DUTY=(Bench::DUTY_PERCENT*1023+50)/100;
// The 10-bit maximum requests full-on via Arduino-ESP32 ledcWrite.
static_assert(DC_DUTY==1023 && Bench::DUTY_PERCENT==100, "V22B100 must match the full-duty desktop app");
constexpr uint32_t servoDuty(unsigned us){return (us*16384u+10000u)/20000u;}
bool pwm=false,pulseOn=false,driving[2]={};
bool initPWM(){
  // Servo, wheel A, loader A and loader B each have a single owner.
  // Reverse inputs stay low on both axes.
  pwm=ledcAttachChannel(servo,50,14,0) && ledcWrite(servo,0)
     && ledcAttachChannel(wA,20000,10,2) && ledcWrite(wA,0)
     && ledcAttachChannel(m1a,20000,10,3) && ledcWrite(m1a,0)
     && ledcAttachChannel(m1b,20000,10,4) && ledcWrite(m1b,0);
  if(!pwm)for(uint8_t p:drive)low(p);
  return pwm;
}
bool sleepMotor(){
  watchDriver=false;
  digitalWrite(sleepN,LOW);
  bool ok=pwm;
  for(unsigned i=0;i<2;i++){
    if(pwm && !ledcWrite(motorPin[i],0))ok=false;
    driving[i]=false;
  }
  if(pwm && !ledcWrite(m1b,0))ok=false;
  // The same brief nFAULT transition can occur when entering sleep.
  delayMicroseconds(1200);
  return ok && !digitalRead(sleepN);
}
void park(){
  bool ok=sleepMotor();
  if(pwm && !ledcWrite(servo,0))ok=false;
  pulseOn=false;
  if(!ok){
    if(pwm){ledcDetach(servo);ledcDetach(wA);ledcDetach(m1a);ledcDetach(m1b);}
    for(uint8_t p:drive)low(p);
    pwm=false;
  }
}
bool healthy(bool remote){
  return pwm && (remote ? !usbPresent() : usb()) && driverOK()
      && !ledcRead(m1b) && !digitalRead(wB);
}
bool writeOutputs(Bench::Control &c,bool remote){
  if(!c.enabled() && watchDriver && !sleepMotor())return false;
  if(!healthy(remote) || faultIRQ)return false;
  const bool wantPulse=c.servoId()!=0;
  if(wantPulse && (c.enabled() || digitalRead(sleepN)))return false;
  if(wantPulse!=pulseOn){
    const uint32_t output=servoDuty(c.servoPose().widthUs);
    if((wantPulse && !output) || !ledcWrite(servo,output))return false;
    pulseOn=wantPulse;
  }
  if(c.enabled() && !watchDriver){
    if(pulseOn || ledcRead(servo))return false;
    for(unsigned i=0;i<2;i++)
      if(c.axis(i).running || driving[i] || ledcRead(motorPin[i]))return false;
    // Keep both bridges at zero while nFAULT settles. Any subsequent falling
    // edge disables both bridges immediately, including the 8 ms observation.
    digitalWrite(sleepN,HIGH);
    delayMicroseconds(1200);
    watchDriver=true;
    if(!healthy(remote) || !digitalRead(sleepN) || faultIRQ)return false;
    c.awake(millis());
  }
  if(c.enabled() && (!watchDriver || !digitalRead(sleepN)))return false;
  for(unsigned i=0;i<2;i++){
    bool run=c.axis(i).running;
    if(run==driving[i])continue;
    if(run && (!watchDriver || faultIRQ || !healthy(remote) || !digitalRead(sleepN)))return false;
    if(!ledcWrite(motorPin[i],run ? DC_DUTY : 0))return false;
    driving[i]=run;
  }
  return !faultIRQ && healthy(remote);
}
} // namespace Board

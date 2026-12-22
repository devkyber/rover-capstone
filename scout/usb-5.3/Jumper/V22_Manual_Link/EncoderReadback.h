#pragma once
// Read-only input diagnostics, no motion commands. Pins in printed/bit order
// wheel A, wheel B, loader A, loader B, then GPIO4 (unconnected reference).
namespace EncDiag {
constexpr uint8_t pins[]={Board::wheelEncA,Board::wheelEncB,Board::encA,Board::encB,4};
unsigned up[5]{},dn[5]{},rise[5]{},fall[5]{};
bool ran=false, gotSample=false;
unsigned bits=0, changed[4]{};
uint32_t previous=0;
bool bias(uint8_t p,gpio_pull_mode_t mode){
  return gpio_set_pull_mode((gpio_num_t)p,mode)==ESP_OK;
}
int value(uint8_t p){return gpio_get_level((gpio_num_t)p);}
bool lowPower(){
  return digitalRead(Board::vbus) && !digitalRead(Board::sleepN) &&
    !digitalRead(Board::servo) && Board::batteryMv()<3000;
}
unsigned transition(uint8_t p,bool high){
  if(!bias(p,high?GPIO_PULLDOWN_ONLY:GPIO_PULLUP_ONLY))return 999;
  delayMicroseconds(500);
  if(value(p)==int(high))return 301;
  uint32_t start=micros();
  if(!bias(p,high?GPIO_PULLUP_ONLY:GPIO_PULLDOWN_ONLY))return 999;
  while(value(p)!=int(high))if(micros()-start>=300)return 300;
  return micros()-start;
}
unsigned mid(uint8_t p,bool high){
  unsigned v[9];
  for(int i=0;i<9;i++){
    unsigned x=transition(p,high);
    int j=i;
    while(j && v[j-1]>x){v[j]=v[j-1];--j;}
    v[j]=x;
  }
  return v[4];
}
void beforeCounters(){
  // Run just once before PCNT/IMU/PWM initialization. No output mode on these lines.
  for(int i=0;i<5;i++){if(!lowPower())return; delay(2);}
  bool ok=true;
  for(auto p:pins)pinMode(p,INPUT);
  for(int k=0;k<32 && ok;k++){
    if(!lowPower()){ok=false; break;}
    for(auto p:pins)ok=bias(p,GPIO_PULLDOWN_ONLY) && ok;
    delayMicroseconds(800);
    for(int i=0;i<5;i++)dn[i]+=value(pins[i]);
    for(auto p:pins)ok=bias(p,GPIO_PULLUP_ONLY) && ok;
    delayMicroseconds(800);
    for(int i=0;i<5;i++)up[i]+=value(pins[i]);
  }
  for(int i=0;i<5 && ok;i++){
    if(!lowPower()){ok=false; break;}
    if(up[i]==32 && dn[i]==0){
      rise[i]=mid(pins[i],true);
      fall[i]=mid(pins[i],false);
    }
  }
  for(auto p:pins)ok=bias(p,GPIO_FLOATING) && ok;
  delay(2);
  ran=ok && lowPower();
}
void sample(){
  unsigned next=0;
  for(unsigned i=0;i<4;i++)next|=unsigned(value(pins[i]))<<i;
  // Observed changes at loop rate only, not an edge counter. Hardware PCNT
  // captures changes between samples and provides the signed x4 count.
  if(gotSample)for(unsigned i=0;i<4;i++)changed[i]+=((bits^next)>>i)&1u;
  bits=next; gotSample=true;
}
void report(const Bench::Input &s,uint32_t session){
  if(s.ms-previous<100)return;
  previous=s.ms;
  Serial.printf("E22 %u %u %d %d %u %d %d %u %u %u %u %d %d %d %d\n",
    unsigned(session),unsigned(s.ms),s.mv,s.encOK,bits,s.ticks[0],s.ticks[1],
    changed[0],changed[1],changed[2],changed[3],digitalRead(Board::sleepN),
    Board::driving[0],Board::driving[1],Board::pulseOn);
  static uint32_t lastBias=0;
  if(!lastBias || s.ms-lastBias>=1000){
    lastBias=s.ms;
    Serial.printf("P22 %u %d %u %u %u %u %u %u %u %u %u %u %u %u %u %u %u %u %u %u %u %u\n",
      unsigned(session),ran,up[0],dn[0],rise[0],fall[0],up[1],dn[1],rise[1],fall[1],
      up[2],dn[2],rise[2],fall[2],up[3],dn[3],rise[3],fall[3],up[4],dn[4],rise[4],fall[4]);
  }
}
}

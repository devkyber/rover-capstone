#pragma once
#include <cstdlib>
#include <cmath>
#include <cstring>
#include <cstdint>
#include <cstdio>
#include <string>
#include <sstream>
#include <cassert>
#include <cstdarg>
#include <vector>
#include <deque>

#define CONFIG_IDF_TARGET_ESP32S3 1
#define ARDUINO_USB_MODE 1
#define ARDUINO_USB_CDC_ON_BOOT 1
#define ARDUINO_ISR_ATTR
constexpr int MSBFIRST=1,SPI_MODE3=3,OUTPUT=1,INPUT=0,LOW=0,HIGH=1,FALLING=1,CHANGE=3,GPIO_NUM_8=8,GPIO_OUT_W1TC_REG=1;
uint64_t now=0;
uint32_t millis(){return uint32_t(now/1000);}
void delay(uint32_t ms){now+=ms*1000;}
void delayMicroseconds(uint32_t us){now+=us;}
using gpio_num_t=int;
using irq=void(*)();
irq irqs[50]={}; int modes[50]={};
unsigned level[50]={}, duty[50]={}, hz[50]={}, bits[50]={};
uint64_t wakeTime=0,energizedTime=0;
bool pulseFault=false,awakeFault=false,ledcFail=false,holdFault=false;
int sensorMv=1835;
void gpio_set_level(int pin,int val){
  int old=level[pin];level[pin]=val;
  if(pin==8 && old!=val){
    if(val)wakeTime=now;
    if(pulseFault){
      level[3]=0;
      if(irqs[3])irqs[3]();
      delayMicroseconds(237);
      level[3]=holdFault ? 0:1;
    }
  }else if(old!=val && (!val || modes[pin]==CHANGE) && irqs[pin])irqs[pin]();
}
void digitalWrite(int p,int v){gpio_set_level(p,v);}
void REG_WRITE(int,int mask){assert(mask==256);level[8]=0;}
void pinMode(int,int){}
int digitalRead(int p){return level[p];}
int host=-1;
bool usb_serial_jtag_is_connected(){return host<0 ? level[35] : host;}
constexpr int ESP_RST_POWERON=1;
int reason=1;
int esp_reset_reason(){return reason;}
int analogReadMilliVolts(int p){assert(p==1);return sensorMv;}
int digitalPinToInterrupt(int p){return p;}
void attachInterrupt(int p,irq fn,int mode){irqs[p]=fn;modes[p]=mode;}
bool ledcAttachChannel(int pin,int freq,int res,int){hz[pin]=freq; bits[pin]=res; return true;}
bool ledcWrite(int pin,uint32_t val){
  if(ledcFail && val)return false;
  if(val){
    if(pin==36){
      assert(!level[8] && !duty[21] && !duty[14] && !duty[41] && hz[36]==50 && bits[36]==14);
      assert(val==1881 || val==1121 || val==1375 || val==1206);
    }else{
      assert(level[8] && level[3] && !level[44] && !level[14]);
      assert(bool(level[35])==usb_serial_jtag_is_connected());
      assert((pin==21 || pin==41) && !duty[36] && !duty[14] && val==1023);
      assert(hz[pin]==20000 && bits[pin]==10 && now-wakeTime>=9200);
      energizedTime=now;
    }
  }
  duty[pin]=val;return true;
}
uint32_t ledcRead(int pin){return duty[pin];}
bool ledcDetach(int pin){hz[pin]=0;return true;}
struct SPISettings{SPISettings(int,int,int){}};
struct SPIStub{
  uint8_t reg[256]={},idx=0;bool first=false,read=false;
  void begin(int,int,int,int){
    reg[0x0f]=0x6c; reg[0x1e]=3;
    reg[0x23]=1;reg[0x24]=0x80;reg[0x25]=0xff;
    reg[0x2d]=4;
  }
  void beginTransaction(const SPISettings&){first=true;}
  void endTransaction(){}
  uint8_t transfer(uint8_t v){
    if(first){idx=v&127;read=v&128;first=false;return 0;}
    if(read)return reg[idx++];
    reg[idx]=(idx==0x12 && v==1) ? 0:v;
    return 0;
  }
}SPI;
struct SerialStub{
  std::deque<char> in;
  std::vector<std::string> out;
  void send(std::string msg){msg+='\n';in.insert(in.end(),msg.begin(),msg.end());}
  void begin(int){}
  void setTxBufferSize(int){}
  void setRxBufferSize(int){}
  void setTxTimeoutMs(int){}
  void printf(const char *fmt,...) __attribute__((__format__(__printf__,2,3))){
    char buf[512];va_list ap;va_start(ap,fmt);vsnprintf(buf,sizeof buf,fmt,ap);va_end(ap);
    out.emplace_back(buf);
  }
  void println(const char* s){out.emplace_back(std::string(s)+"\n");}
  int available(){return !in.empty();}
  int read(){int v=in.front();in.pop_front();return v;}
}Serial;
using pcnt_unit_handle_t=int*;
using pcnt_channel_handle_t=int*;
using esp_err_t=int;
constexpr int ESP_OK=0,PCNT_CHANNEL_EDGE_ACTION_INCREASE=1,PCNT_CHANNEL_EDGE_ACTION_DECREASE=-1;
constexpr int PCNT_CHANNEL_LEVEL_ACTION_KEEP=1,PCNT_CHANNEL_LEVEL_ACTION_INVERSE=2;
#define ESP_RETURN_ON_ERROR(code,tag,text) do{auto res=(code); if(res)return res;}while(0)
struct pcnt_unit_config_t{int low_limit,high_limit;struct{bool accum_count;}flags;};
struct pcnt_chan_config_t{int edge_gpio_num,level_gpio_num;};
struct pcnt_glitch_filter_config_t{int max_glitch_ns;};
int ticks[2],nUnits=0,nCh=0,channelStub;
int pcnt_new_unit(pcnt_unit_config_t *p,int **h){
  assert(nUnits<2 && p->flags.accum_count && p->high_limit==30000 && p->low_limit==-30000);
  *h=&ticks[nUnits++];return 0;
}
int pcnt_new_channel(int *unit,pcnt_chan_config_t *pins,int **channel){
  int map[]={2,37,12,13};
  assert(nCh<4 && unit==&ticks[nCh/2] && pins->edge_gpio_num==map[nCh] && pins->level_gpio_num==map[nCh^1]);
  ++nCh;*channel=&channelStub;return 0;
}
int pcnt_channel_set_edge_action(int*,int,int){return 0;}
int pcnt_channel_set_level_action(int*,int,int){return 0;}
int pcnt_unit_set_glitch_filter(int*,const pcnt_glitch_filter_config_t*){return 0;}
int pcnt_unit_add_watch_point(int*,int){return 0;}
int pcnt_unit_enable(int*){return 0;}
int pcnt_unit_clear_count(int* p){*p=0;return 0;}
int pcnt_unit_start(int*){return 0;}
int pcnt_unit_get_count(int* p,int* dest){*dest=*p;return 0;}
uint32_t esp_random(){static uint32_t r=40;return r+=2;}
void esp_restart(){std::abort();}
void vTaskDelay(int){}
int pdMS_TO_TICKS(int n){return n;}
constexpr int pdPASS=1;
int xTaskCreate(void(*)(void*),const char*,int,void*,int,void*){return pdPASS;}

enum gpio_pull_mode_t {GPIO_FLOATING,GPIO_PULLUP_ONLY,GPIO_PULLDOWN_ONLY};
uint32_t micros(){return now++;}
int gpio_get_level(int p){return level[p];}
int gpio_set_pull_mode(int p,gpio_pull_mode_t m){
  assert(!nUnits && !level[8] && !level[36] && !duty[21] && !duty[41]);
  assert(p==2||p==37||p==12||p==13||p==4);
  level[p]=(p==2||p==13) ? 0 : (p==4 ? m==GPIO_PULLUP_ONLY : 1);
  return 0;
}

void esp_fill_random(void *p,size_t n){
  for(size_t i=0;i<n;i++)((uint8_t*)p)[i]=uint8_t(esp_random());
}

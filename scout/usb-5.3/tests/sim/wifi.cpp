// No network: joined remains false. Exercise the USB provisioning path and AP startup.
#include "Arduino.h"
#include "../../Jumper/V22_Manual_Link/V22_Manual_Link.ino"
using std::string;
static void step(int n=1){
  for(int i=0;i<n;i++){
    loop();
    assert(!level[8] && !duty[41] && !duty[21] && !duty[36] && !duty[14]);
    assert(App::radio.peer<0 && App::radio.server<0);
  }
}
static void query(const string &line,const string &expected){
  Serial.out.clear();Serial.send(line);
  step(8);
  int matches=0;
  for(const auto &s:Serial.out)if(s==expected+"\n")matches++;
  assert(matches==1);
}
int main(){
  level[3]=1;
  host=level[35]=0;sensorMv=1835;
  setup();step(900);
  assert(!App::radio.active);
  gpio_set_level(35,1);host=1;step(50);
  query("V22_WIFI_STATUS","W22 configured=0 mode=NONE writable=0");
  query("V22_WIFI_CLEAR","W22 DENIED");
  sensorMv=500;step(40);
  query("V22_WIFI_STATUS","W22 configured=0 mode=NONE writable=1");
  query("V22_WIFI_SET AP 78 00 01","W22 DENIED");
  string id,pass;
  for(int i=0;i<31;i++)id+="54";
  for(int i=0;i<63;i++)pass+="39";
  query("V22_WIFI_SET AP "+id+" "+pass+" "+string(64,'a'),"W22 OK");
  query("V22_WIFI_STATUS","W22 configured=1 mode=AP writable=1");
  assert(!App::radio.active && App::radio.store.loaded);
  sensorMv=1835;step(10);
  gpio_set_level(35,0);host=1;step(650);
  assert(!App::radio.active); // SOF alone is a veto.
  host=0;step(200);assert(!App::radio.active);
  step(300);assert(App::radio.active && WiFi.wireless==WIFI_AP);
  gpio_set_level(35,1);step(500);assert(!App::radio.active); // VBUS without data
  host=1;sensorMv=500;step(20);
  query("V22_WIFI_CLEAR","W22 OK");
  query("V22_WIFI_STATUS","W22 configured=0 mode=NONE writable=1");
  assert(!App::radio.store.loaded);
  puts("PASS no auto-start, USB-only provisioning, longest AP credentials, SOF/VBUS veto and clear");
}

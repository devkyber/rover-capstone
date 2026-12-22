#pragma once
#include <netinet/in.h>
// In the host simulator even a listener can only ever bind to loopback.
#undef INADDR_ANY
#define INADDR_ANY INADDR_LOOPBACK
enum {WIFI_OFF,WIFI_STA,WIFI_AP,WL_CONNECTED=5};
struct SimWiFi{
  int wireless=WIFI_OFF;
  bool joined=false;
  void persistent(bool){}
  void setHostname(const char*){}
  void begin(const char*,const char*){}
  void setSleep(bool){}
  void setAutoReconnect(bool){}
  void reconnect(){}
  bool mode(int m){wireless=m;return true;}
  bool softAP(const char*,const char*,int,bool,int){return wireless==WIFI_AP;}
  int softAPgetStationNum()const{return joined?1:0;}
  int status()const{return joined?WL_CONNECTED:0;}
} WiFi;

#pragma once
#include <Preferences.h>
#include <esp_rom_crc.h>
namespace Run {
  Preferences nv;
  bool storage=false;
}
#include <stdint.h>
#include <string.h>

namespace Radio {
inline int digit(char c){
  if('0'<=c && c<='9')return c-'0';
  return c>='a' && c<='f'?10+c-'a':-1;
}
inline bool unhex(const char *src,size_t n,uint8_t *out){
  for(size_t i=0;i<n;i++){
    int a=digit(src[i*2]),b=digit(src[i*2+1]);
    if(a<0 || b<0)return false;
    out[i]=uint8_t(16*a+b);
  }
  return true;
}
inline void hex(const uint8_t *p,size_t n,char *dest){
  constexpr char abc[]="0123456789abcdef";
  for(size_t i=0;i<n;i++){
    *dest++=abc[p[i]>>4];*dest++=abc[p[i]&15];
  }
  *dest=0;
}
struct Config {
  uint32_t magic=0x4a323201;
  char ssid[33]{},pass[64]{};
  uint8_t key[32]{};
  uint8_t ap=0,reserved[2]{};
  uint32_t crc=0;
  uint32_t digest()const{
    return esp_rom_crc32_le(0,reinterpret_cast<const uint8_t*>(this),offsetof(Config,crc));
  }
  bool valid()const{
    if(magic!=0x4a323201 || ap>1 || !ssid[0] || ssid[32] || (ap && ssid[31]) ||
       pass[63] || strlen(pass)<8 || digest()!=crc)return false;
    for(const char* p=pass;*p;p++)if(*p<32 || *p>126)return false;
    uint8_t any=0;
    for(auto b:key)any|=b;
    return any;
  }
  bool parse(const char *s){
    if(!strncmp(s,"STA ",4)){ap=0;s+=4;}
    else if(!strncmp(s,"AP ",3)){ap=1;s+=3;}
    else return false;
    const char *a=strchr(s,' ');
    if(!a)return false;
    const char *b=strchr(a+1,' ');
    if(!b)return false;
    size_t id=a-s,pw=b-a-1;
    if(!id || id>(ap?62u:64u) || id%2 || pw<16 || pw>126 || pw%2 || strlen(b+1)!=64)return false;
    if(!unhex(s,id/2,(uint8_t*)ssid) || !unhex(a+1,pw/2,(uint8_t*)pass) ||
       !unhex(b+1,32,key) || strlen(ssid)!=id/2 || strlen(pass)!=pw/2)return false;
    for(size_t i=0;i<id/2;i++)if(uint8_t(ssid[i])<32 || ssid[i]==127)return false;
    crc=digest();
    return valid();
  }
};
struct Store {
  Config config{};
  bool loaded=false;
  void load(){
    config={};
    loaded=Run::storage && Run::nv.isKey("wifi") &&
      Run::nv.getBytesLength("wifi")==sizeof(config) &&
      Run::nv.getBytes("wifi",&config,sizeof(config))==sizeof(config) && config.valid();
  }
  bool command(const char *line,bool canWrite){
    if(strncmp(line,"V22_WIFI_",9))return false;
    if(!strcmp(line,"V22_WIFI_STATUS")){
      Serial.printf("W22 configured=%d mode=%s writable=%d\n",int(loaded),
                    !loaded?"NONE":config.ap?"AP":"STA",int(canWrite));
      return true;
    }
    bool ok=false;
    if(canWrite && !strcmp(line,"V22_WIFI_CLEAR")){
      const bool removed=!Run::nv.isKey("wifi") || Run::nv.remove("wifi");
      load();ok=removed && !loaded;
    }else if(canWrite && !strncmp(line,"V22_WIFI_SET ",13)){
      Config c{};
      if(c.parse(line+13)){
        const bool written=Run::nv.putBytes("wifi",&c,sizeof(c))==sizeof(c);
        load();ok=written && loaded && !memcmp(&config,&c,sizeof(c));
      }
    }
    Serial.println(ok?"W22 OK":"W22 DENIED");
    return true;
  }
};
} // namespace Radio

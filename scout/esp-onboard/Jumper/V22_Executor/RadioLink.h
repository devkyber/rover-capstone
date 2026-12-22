#pragma once
#include "RadioConfig.h"
#include "Protocol.h"
#include <WiFi.h>
#include <ESPmDNS.h>
#include <mbedtls/md.h>
#include <fcntl.h>
#include <errno.h>
#include <unistd.h>
#include <sys/socket.h>
#include <netinet/in.h>
#include <netinet/tcp.h>

namespace Radio {
constexpr uint32_t HEARTBEAT_MS=Bench::LINK_MS, START_MAX_AGE=180;
constexpr size_t MAX_REPLY=5000;
constexpr uint16_t PORT=9000;
enum class Op { NONE, STATUS, PING, STOP, STOPW, STOPL, WHEEL, LOAD, PULL, LOCK, RELEASE, CENTER, CALIBRATE, CANCEL_CAL, HISTORY, HISTORY1, HISTORY2, HISTORY3 };
inline Op parseOp(const char* text){
  static constexpr const char *names[]={"","STATUS","PING","STOP","STOPW","STOPL",
                                         "WHEEL","LOAD","PULL","LOCK","RELEASE","CENTER",
                                         "CALIBRATE","CANCEL_CAL","HISTORY","HISTORY1","HISTORY2","HISTORY3"};
  for(unsigned i=1;i<sizeof(names)/sizeof(*names);i++)
    if(!strcmp(text,names[i]))return Op(i);
  return Op::NONE;
}
inline Bench::Channel channel(Op op){
  switch(op){
    case Op::WHEEL: return Bench::Wheel;
    case Op::LOAD: return Bench::Loader;
    case Op::PULL: return Bench::ServoPull;
    case Op::LOCK: return Bench::ServoLock;
    case Op::RELEASE: return Bench::ServoRelease;
    case Op::CENTER: return Bench::ServoCenter;
    default: return Bench::Invalid;
  }
}

struct Session {
  char nonce[33]{};
  uint32_t seq=0,stamp=0,lastRx=0,beat=0;
  void prepare(){
    uint8_t random[16];
    esp_fill_random(random,sizeof(random)); // RF enabled before accepting clients.
    hex(random,sizeof(random),nonce);
    seq=stamp=0;
    lastRx=beat=millis();
  }
  bool sign(const Config &cfg,char direction,const char *body,char *tag)const{
    static char message[MAX_REPLY+40];  // single owner in loop(), keep off task stack
    const int n=snprintf(message,sizeof(message),"%c %s %s",direction,nonce,body);
    if(n<0 || size_t(n)>=sizeof(message))return false;
    const auto *md=mbedtls_md_info_from_type(MBEDTLS_MD_SHA256);
    uint8_t raw[32]{};
    if(!md || mbedtls_md_hmac(md,cfg.key,sizeof(cfg.key),(const uint8_t*)message,n,raw))return false;
    hex(raw,sizeof(raw),tag);return true;
  }
  Op verify(const Config &cfg,char *line){
    char *tag=strrchr(line,' ');
    if(!tag || strlen(tag+1)!=64)return Op::NONE;
    *tag++=0;
    char expected[65];
    if(!sign(cfg,'C',line,expected))return Op::NONE;
    volatile uint8_t mismatch=0;
    for(int i=0;i<64;i++)mismatch=uint8_t(mismatch | (expected[i]^tag[i]));
    if(mismatch)return Op::NONE;
    const char *p=line;
    uint32_t next=0,echo=0;
    if(!Bench::Packet::number(p,next) || *p++!=' ' || !Bench::Packet::number(p,echo) ||
       *p++!=' ' || !next || next!=seq+1 || echo!=stamp)return Op::NONE;
    const Op op=parseOp(p);
    if(op==Op::NONE || (!seq && op!=Op::STATUS))return Op::NONE;
    const bool motion=channel(op)!=Bench::Invalid;
    if((motion || op==Op::CALIBRATE || op==Op::CANCEL_CAL) && millis()-stamp>=START_MAX_AGE)return Op::NONE;
    seq=next;lastRx=millis();
    if(op==Op::PING || motion)beat=lastRx;
    return op;
  }
};

// Sockets use nonblocking reads and writes. No waitForConnectResult, per-byte
// timeout, blocking flush or network retry loop in the actuator path.
struct Link {
  Store store{};
  Session client{};
  int server=-1,peer=-1;
  bool active=false,mdns=false;
  uint32_t lastTry=0,absentSince=0,lastPoll=0;
  char input[112]{},tx[MAX_REPLY+72]{};
  size_t used=0,queued=0,sent=0;
  static void drop(int &fd){if(fd>=0){::close(fd);fd=-1;}}
  static bool nonblock(int fd){return fcntl(fd,F_SETFL,O_NONBLOCK)>=0;}
  static bool again(){return errno==EAGAIN || errno==EWOULDBLOCK || errno==EINTR;}
  void disconnect(){drop(peer);used=queued=sent=0;client={};}
  void stop(){
    disconnect();drop(server);
    if(mdns){MDNS.end();mdns=false;}
    if(active){WiFi.mode(WIFI_OFF);active=false;}
    absentSince=0;
  }
  bool online()const{
    return active && (store.config.ap ? WiFi.softAPgetStationNum()>0 : WiFi.status()==WL_CONNECTED);
  }
  bool listenNow(uint16_t port=PORT){
    server=::socket(AF_INET,SOCK_STREAM,IPPROTO_TCP);
    if(server<0)return false;
    int yes=1;
    setsockopt(server,SOL_SOCKET,SO_REUSEADDR,&yes,sizeof(yes));
    sockaddr_in local{};
    local.sin_family=AF_INET;local.sin_port=htons(port);
    local.sin_addr.s_addr=htonl(INADDR_ANY);
    #ifdef __APPLE__
    local.sin_len=sizeof(local);
#endif
    if(!nonblock(server) || ::bind(server,(sockaddr*)&local,sizeof(local))<0 ||
       ::listen(server,1)<0){drop(server);return false;}
    return true;
  }
  void maintain(){
    if(!store.loaded || Board::usbPresent()){stop();return;}
    const uint32_t now=millis();
    if(!absentSince){absentSince=now;lastTry=now-15000;return;}
    if(now-absentSince<350)return;
    const auto &c=store.config;
    if(!active){
      if(now-lastTry<5000)return;
      lastTry=now;
      WiFi.persistent(false);
      WiFi.setHostname("v22-scout");
      if(c.ap){
        active=WiFi.mode(WIFI_AP) && WiFi.softAP(c.ssid,c.pass,1,false,1);
      }else{
        active=WiFi.mode(WIFI_STA);
        if(active){
          WiFi.setAutoReconnect(true);
          WiFi.begin(c.ssid,c.pass);
        }
      }
      if(!active)WiFi.mode(WIFI_OFF);
      else WiFi.setSleep(false);
      return;
    }
    if(!online()){
      disconnect();drop(server);
      if(mdns){MDNS.end();mdns=false;}
      if(!c.ap && now-lastTry>=15000){lastTry=now;WiFi.reconnect();}
      return;
    }
    if(server<0 && listenNow() && !c.ap)mdns=MDNS.begin("v22-scout");
  }
  bool flushTx(){
    if(sent==queued)return true;
    int n=::send(peer,tx+sent,queued-sent,0);
    if(n<0)return again();
    if(!n)return false;
    sent+=size_t(n);return true;
  }
  bool attach(int fd){
    peer=fd;
    if(!nonblock(fd))return false;
    int yes=1;
    setsockopt(peer,IPPROTO_TCP,TCP_NODELAY,&yes,sizeof(yes));
    client.prepare();
    used=sent=0;
    queued=size_t(snprintf(tx,sizeof(tx),"V22X1 %s\n",client.nonce));
    return flushTx();
  }
  bool reply(const char *body){
    char tag[65];
    if(!client.sign(store.config,'S',body,tag))return false;
    const int n=snprintf(tx,sizeof(tx),"%s %s\n",body,tag);
    if(n<=0 || size_t(n)>=sizeof(tx))return false;
    sent=0;queued=size_t(n);
    return flushTx();
  }
  // false means the owner has expired or disappeared. Never allow a replacement
  // client to take over a run. A valid heartbeat must arrive BEFORE expiry.
  bool poll(bool running,Op &op){
    op=Op::NONE;
    if(!online() || Board::usbPresent())return !running;
    const uint32_t now=millis();
    if(running && (peer<0 || now-client.beat>=HEARTBEAT_MS))return false;
    if(peer>=0 && now-client.lastRx>=(client.seq?3000u:1500u))return false;
    if(now-lastPoll<3)return true;
    lastPoll=now;
    if(peer<0){
      if(server<0)return true;
      int fd=::accept(server,nullptr,nullptr);
      if(fd<0){if(!again())drop(server);return true;}
      return attach(fd);
    }
    if(!flushTx())return false;
    if(sent<queued)return true;
    const int n=::recv(peer,input+used,sizeof(input)-used,0);
    if(n<0)return again();
    if(!n)return false;
    const size_t end=used+size_t(n);
    for(;used<end;used++){
      const char c=input[used];
      if(c=='\n'){
        if(used+1!=end)return false; // one outstanding request maximum
        input[used]=0;used=0;
        op=client.verify(store.config,input);
        return op!=Op::NONE && !Board::usbPresent();
      }
      if(c<32 || c>126)return false;
    }
    return used<sizeof(input);
  }
};
} // namespace Radio

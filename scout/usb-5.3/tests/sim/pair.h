#pragma once
// Test key and network exist only in the mock driver, never in the sketch.
#include "../../Jumper/V22_Manual_Link/V22_Manual_Link.ino"
#include <cassert>
#include <string>
#include <csignal>
void pairBoard(bool ap=false){
  Radio::Config c{};
  bool ok=c.parse(((ap?std::string("AP "):std::string("STA "))+
    "74657374 73796e746865746963 "+std::string(64,'a')).c_str());
  assert(ok);
  Preferences::data["v22jet80/wifi"]=std::string((char*)&c,sizeof(c));
}
// Pre-connected private sockets. The dummy descriptor makes listenNow unnecessary.
void plugPeer(int fd){
  signal(SIGPIPE,SIG_IGN);
  auto &r=App::radio;
  WiFi.joined=true;
  assert(r.active && r.store.loaded && r.peer<0);
  r.server=dup(0);
  assert(r.server>=0);
  assert(r.attach(fd));
}

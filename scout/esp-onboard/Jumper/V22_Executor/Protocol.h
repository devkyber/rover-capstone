#pragma once
#include <stdint.h>
#include <string.h>
#include "Control.h"

namespace Bench {
struct Packet {
  char op=0;
  uint32_t boot=0, stamp=0, id=0;

  Channel channel()const{
    switch(op){
      case 'W': return Wheel;
      case 'L': return Loader;
      case 'P': return ServoPull;
      case 'H': return ServoLock;
      case 'R': return ServoRelease;
      case 'C': return ServoCenter;
      default: return Invalid;
    }
  }

  static bool number(const char *&p,uint32_t &dest){
    uint32_t n=0;
    unsigned len=0;
    while(*p>='0' && *p<='9'){
      const unsigned digit=unsigned(*p++-'0');
      if(++len>10 || n>(UINT32_MAX-digit)/10)return false;
      n=n*10+digit;
    }
    dest=n; return len!=0;
  }
  bool parse(const char *line){
    op=*line;
    if(op!='K' && channel()==Invalid)return false;
    ++line;
    return *line++==' ' && number(line,boot) && *line++==' ' && number(line,stamp)
        && *line++==' ' && number(line,id) && id!=0 && !*line;
  }
  bool valid(uint32_t session,uint32_t now)const{
    return boot==session && now-stamp<=180;
  }
};
} // namespace Bench

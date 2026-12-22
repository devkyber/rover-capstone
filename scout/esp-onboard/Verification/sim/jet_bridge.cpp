// TCP loopback only: simulated GPIO, quadrature, IMU, VBUS and ADC.
#include "Arduino.h"
#include "pair.h"
#include <chrono>
#include <thread>
#include <iostream>
#include <fcntl.h>
static_assert(INADDR_ANY==INADDR_LOOPBACK,"loopback tests only");
int main(){
  signal(SIGPIPE,SIG_IGN);
  pairBoard();
  level[3]=1;host=level[35]=0;sensorMv=1835;
  setup();
  for(int i=0x22;i<=0x2d;i++)SPI.reg[i]=0;
  SPI.reg[0x2a]=SPI.reg[0x2c]=0xd4; // tilted 45 degrees
  SPI.reg[0x2b]=SPI.reg[0x2d]=2;
  for(int i=0;i<900;i++)loop();
  auto &r=App::radio;
  assert(r.active && App::ctrl.idle() && !level[8] && !duty[36]);
  WiFi.joined=true;
  assert(r.listenNow(0));
  sockaddr_in address{};
  socklen_t sz=sizeof(address);
  assert(!getsockname(r.server,(sockaddr*)&address,&sz) && ntohl(address.sin_addr.s_addr)==INADDR_LOOPBACK);
  std::cout<<ntohs(address.sin_port)<<std::endl;
  assert(fcntl(0,F_SETFL,O_NONBLOCK)>=0);
  auto edge=std::chrono::steady_clock::now();
  for(int i=0;i<25000;i++){
    SPI.reg[0x1e]=(i%5==0 || i%5==2) ? 3:0;
    if(level[8] && duty[41])ticks[0]+=2;
    if(level[8] && duty[21])ticks[1]-=12;
    assert(!level[44] && !duty[14]);
    loop();
    char cmd;
    if(read(0,&cmd,1)==1 && cmd=='U'){
      assert(level[8] && duty[41]);
      const auto &ref=App::reference;
      assert(ref.valid && ref.jump.id==1 && ref.jump.valid);
      const auto saved=ref.net();
      gpio_set_level(35,1);assert(!level[8]);
      for(int i=0;i<500;i++)loop();
      assert(!r.active && r.peer<0 && !App::capable() && App::ctrl.locked && App::ctrl.idle());
      assert(!level[8] && !duty[21] && !duty[41] && !duty[36]);
      host=1;loop();App::command("STOP");
      assert(App::capable() && !level[8]);
      assert(ref.valid && ref.net()==saved);
      return 0;
    }
    edge+=std::chrono::milliseconds(1);
    std::this_thread::sleep_until(edge);
  }
  return 3;
}

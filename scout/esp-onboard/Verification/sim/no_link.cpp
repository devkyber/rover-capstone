// A deterministic IMU clock with no command loop, no client, and no output.
#include "Arduino.h"
#include "pair.h"
#include <cmath>
using namespace Onboard;
void value(int index,int16_t v){
  SPI.reg[index]=uint8_t(v);
  SPI.reg[index+1]=uint8_t(v>>8);
}
void sampleFor(int ticks,int rate=0) {
  value(0x24,rate);
  value(0x26,rate);
  for(int i=0;i<ticks;++i){
    now+=2400;
    engine.pollIMU();
    assert(!level[8] && !duty[36] && !duty[41] && !duty[21] && App::radio.peer<0);
  }
}
int main(){
  host=level[35]=0; level[3]=1;
  setup();
  for(int i=0x22;i<=0x2d;i++) SPI.reg[i]=0;
  value(0x2a,724);value(0x2c,724);
  sampleFor(900);
  assert(engine.pose.canForward && engine.calibration(false));
  sampleFor(1260);
  assert(engine.pose.headingValid && fabs(engine.pose.heading)<.1);
  // Gyro along vertical rotates the heading about 32 degrees in 1 second.
  engine.referenced=true;engine.seen=true;engine.net=263747;
  sampleFor(416,-323);sampleFor(2);
  const auto &p=engine.flight.current;
  assert(p.valid && !p.frozen && fabs(p.az-32)<.25 && fabs(p.el-45)<.1);
  assert(fabs(p.range-5.94)<.02);
  const double az=p.az;
  Measure::Jump fake{1,millis(),engine.net,true};
  engine.record(fake);
  engine.seen=false;engine.net=0;
  // Return to near-zero heading, let the 3s session timeout elapse without a host.
  sampleFor(416,323);sampleFor(1600);
  assert(engine.pose.headingValid && fabs(engine.pose.heading)<.2);
  assert(engine.flight.current.frozen && fabs(engine.flight.current.az-az)<.01);
  assert(engine.flight.historySize()==1 && engine.flight.latest()->id==1);
  // New preview does not overwrite the most recent retained observation.
  engine.seen=true;engine.net=160000;sampleFor(20);
  assert(!engine.flight.current.frozen && engine.flight.current.valid);
  assert(fabs(engine.flight.current.x0-engine.flight.latest()->x)<1e-9);
  assert(fabs(engine.flight.latest()->az-az)<.01);
  Snapshot out;
  out.current=engine.flight.current;
  out.last=*engine.flight.latest();
  out.boot=out.ms=UINT32_MAX;out.status="CALIBRATING";
  out.prediction="Waiting for a calibrated heading and elevation.";
  char data[Radio::MAX_REPLY]{};
  // Reserve MORE than the signed board prefix. Encode full path plus history summary.
  Writer writer(data,sizeof(data),900);
  assert(writer.finish(out,-1) && writer.pos<Radio::MAX_REPLY);
  Writer tiny(data,120,1);assert(!tiny.finish(out,-1));
  SPI.reg[0x1e]=0;sampleFor(20);
  assert(!engine.pose.headingValid && !engine.flight.current.valid);
  assert(engine.flight.historySize()==1);
  printf("PASS isolated sampler: heading %.2f deg, retained %.3f m, no client or output, %zu bytes with 900 byte prefix\n",
         az,engine.flight.latest()->radius,writer.pos);
}

#include "Arduino.h"
#include "../../Jumper/V22_Manual_Link/V22_Manual_Link.ino"
int main(){
  sensorMv=520;level[3]=level[35]=1;setup();
  assert(EncDiag::ran && nUnits==2 && nCh==4);
  for(int i=0;i<4;i++)assert(EncDiag::up[i]==EncDiag::dn[i] && EncDiag::up[i]==(i==1||i==2?32:0));
  assert(EncDiag::up[4]==32 && !EncDiag::dn[4]);
  for(int i=0;i<1600;i++){
    if(i==500){level[2]=1;++ticks[0];}
    if(i==900){level[13]=1;--ticks[1];}
    loop();assert(!App::capable() && !level[8] && !duty[21] && !duty[36] && !duty[41]);
  }
  assert(EncDiag::bits==15 && EncDiag::changed[0]==1 && EncDiag::changed[3]==1);
  assert(!EncDiag::changed[1] && !EncDiag::changed[2]);
  for(auto &row:Serial.out){
    std::istringstream s(row);std::string w;int n=0;
    while(s>>w)n++;
    assert(n==(row.find("P22")==0?23:row.find("E22")==0?16:28));
  }
  puts("PASS low-power probe, static/reference inputs, sampled transitions, idle telemetry, all outputs inactive");
}

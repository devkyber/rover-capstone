#include "Arduino.h"
#include "../../Jumper/V22_Manual_Link/V22_Manual_Link.ino"
using std::string;
void off(){assert(!level[8] && !duty[41] && !duty[21] && !duty[36]);}
void step(){
  if(duty[41] && level[8])ticks[0]+=2;
  if(duty[21] && level[8])ticks[1]-=3;
  loop();
}
void send(const string &msg,const string &response){
  size_t n=Serial.out.size();
  Serial.send(msg);
  step();
  if(!response.empty()){
    if(n>=Serial.out.size() || Serial.out[n]!=response+"\n"){
      fprintf(stderr,"Unexpected answer for %s, expected %s, actual %s\n",msg.c_str(),response.c_str(),
        n>=Serial.out.size()?"-":Serial.out[n].c_str());std::abort();
    }
  }
}
void cmd(char op,int id,bool ok=true){
  auto num=std::to_string(id);
  send(string(1,op)+" "+std::to_string(App::session)+" "+std::to_string(millis())+" "+num,
       op=='K'?"":"ACK "+num+(ok?" OK":" REJECT"));
}
void advance(int ms){
  auto start=millis();
  while(millis()-start<unsigned(ms)){
    if(millis()%57==0){
      if(App::ctrl.axis(0).id)cmd('K',App::ctrl.axis(0).id);
      if(App::ctrl.axis(1).id)cmd('K',App::ctrl.axis(1).id);
      if(App::ctrl.servoId())cmd('K',App::ctrl.servoId());
    }
    step();
  }
}
void checkPose(int id,int angle,unsigned power){
  assert(!duty[41] && !duty[21] && !level[8] && duty[36]==power);
  App::report();
  std::istringstream line(Serial.out.back());
  std::vector<string> fields;
  string field;
  while(line>>field)fields.push_back(field);
  assert(fields.size()==28 && fields[0]=="V22B100L80");
  assert(fields[7]=="0" && fields[10]=="0");
  assert(fields[13]==std::to_string(id) && fields[21]==std::to_string(angle));
}
void exercisePoses(){
  struct Pose {char op;int angle;unsigned duty;};
  const Pose cases[]={{'P',170,1881},{'H',80,1121},{'R',110,1375},{'C',90,1206}};
  int id=20;
  for(auto p:cases){
    cmd(p.op,id);checkPose(id,p.angle,p.duty);
    cmd('W',100,false);cmd('L',101,false);
    for(auto other:cases)cmd(other.op,102,false);
    advance(770);checkPose(id,p.angle,p.duty);
    advance(30);off();checkPose(0,0,0);
    cmd(p.op,id,false);off();
    cmd(p.op,++id);checkPose(id,p.angle,p.duty);
    send("STOP","ACK 0 STOP");off();checkPose(0,0,0);
    advance(810);off();
    cmd(p.op,++id);checkPose(id,p.angle,p.duty);
    for(int i=0;i<220;i++)step();
    off();checkPose(0,0,0);assert(App::ctrl.locked);
    send("STOP","ACK 0 STOP");off();
    cmd(p.op,++id);checkPose(id,p.angle,p.duty);
    gpio_set_level(35,0);step();off();
    gpio_set_level(35,1);send("STOP","ACK 0 STOP");off();
    ++id;
  }
}
int main(){
  level[35]=level[3]=1;
  setup();step(); off();
  assert(!EncDiag::ran);
  assert(nUnits==2 && nCh==4);
  assert(App::sensor && App::encoder && App::capable());
  assert(Serial.out.front().find("V22B100L80 43 ")==0);
  assert(Serial.out.front().find(" 1 1 IDLE 0 0 0 0 0 0 0 1 0 0 999 179 -90 0 0 0 x 0 0 x 0\n")!=string::npos);
  send("S 43 "+std::to_string(millis())+" 1","ACK 0 REJECT");off();
  send("P 43 "+std::to_string(millis())+" 1 110","ACK 0 REJECT");off();
  send("L 43 0 1","ACK 1 REJECT");
  send("W 43 1 0","ACK 0 REJECT");
  pulseFault=true;
  cmd('W',1);assert(level[8] && !duty[41] && !duty[21]);
  advance(20);assert(duty[41] && !duty[21]);
  cmd('P',2,false);cmd('H',2,false);cmd('R',2,false);cmd('L',2);advance(80);
  assert(duty[41] && duty[21] && !duty[36]);
  send("STOPW","ACK 0 STOPW");
  assert(!duty[41] && duty[21] && level[8]);
  advance(200);
  assert(App::ctrl.axis(0).delta==ticks[0] && App::ctrl.axis(1).delta==ticks[1]);
  send("STOPL","ACK 0 STOPL"); off();
  exercisePoses();
  cmd('W',5);advance(30);gpio_set_level(3,LOW);assert(!level[8]);step();off();
  gpio_set_level(3,HIGH);
  cmd('L',6,false);
  send("STOP","ACK 0 STOP");off();
  cmd('L',6);advance(25);assert(duty[21]);
  gpio_set_level(35,0);assert(!level[8]);step();off();
  gpio_set_level(35,1);send("STOP","ACK 0 STOP");
  holdFault=true;cmd('L',7,false);off();
  holdFault=false;gpio_set_level(3,HIGH);send("STOP","ACK 0 STOP");
  ledcFail=true;cmd('H',8,false);off();ledcFail=false;
  send("STOP","ACK 0 STOP");
  cmd('W',9);cmd('L',10);advance(50);assert(duty[41] && duty[21]);
  send("STOP","ACK 0 STOP");off();
  cmd('L',11);advance(30);sensorMv=1700;advance(20);off();
  for(const auto& line:Serial.out){
    if(line.find("ACK")==0)continue;
    if(line.find("E22 ")==0 || line.find("P22 ")==0)continue;
    std::istringstream stream(line);string s;int n=0;
    while(stream>>s)n++;
    assert(n==28);
  }
  puts("PASS host-only .ino integration, PCNT assignments, SPI frame and 28 fields, P/H/R/C duty and angle, STOP and timeout, concurrent DC, fault/USB/ADC/LEDC cutoffs.");
}

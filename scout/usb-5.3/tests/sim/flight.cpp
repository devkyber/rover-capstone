// Actual sketch against only the in-memory board and a local socket pair.
#include "Arduino.h"
#include "pair.h"
#include <climits>
using std::string;
using std::to_string;
using App::reference;

static void steps(unsigned count){
  while(count--)loop();
}
static void off(){
  assert(!level[8] && !duty[21] && !duty[14] && !duty[41] && !duty[36]);
}
static void sendUSB(const string &msg,const string &reply){
  Serial.out.clear();Serial.send(msg);loop();
  assert(!Serial.out.empty() && Serial.out.front()==reply+"\n");
}
static uint32_t usbCmd(char op,bool accept=true){
  static unsigned id=20;
  string num=to_string(++id);
  sendUSB(string(1,op)+" "+to_string(App::session)+" "+to_string(millis())+" "+num,
          "ACK "+num+(accept?" OK":" REJECT"));
  return App::state.ms;
}
static void stop(){
  sendUSB("STOP","ACK 0 STOP");off();
}
static void check(const string &net,unsigned id,uint32_t ms,const string &frozen,bool seen){
  App::report();
  std::istringstream line(Serial.out.back());
  std::vector<string> fields;
  string s;
  while(line>>s)fields.push_back(s);
  assert(fields.size()==28 && fields[0]=="V22B100L80" && Serial.out.back().back()=='\n');
  assert(fields[11]==to_string(App::ctrl.axis(Bench::Loader).delta));
  assert(fields[22]==to_string(ticks[1]) && fields[23]==net && fields[24]==to_string(id));
  assert(fields[25]==to_string(ms) && fields[26]==frozen && fields[27]==to_string(seen));
}
// Advance the simulated board with regular USB heartbeats. Never attach
// to real motors. Stop one iteration before expiry to catch early zeroing.
static void pulse(char ch,bool moveLate=false){
  const int origin=reference.zero;
  const bool valid=reference.valid,seen=reference.loadSeen;
  const uint32_t began=usbCmd(ch);
  const auto id=App::ctrl.servoId();
  assert(id && duty[36]);
  unsigned next=100;
  while(millis()-began<Bench::SERVO_MS){
    const unsigned elapsed=millis()-began;
    if(moveLate && elapsed==700)++ticks[1];
    if(elapsed>=next){
      Serial.send("K "+to_string(App::session)+" "+to_string(millis())+" "+to_string(id));
      next+=100;
    }
    loop();
    assert(App::ctrl.servoId()==id);
    assert(reference.zero==origin && reference.valid==valid && reference.loadSeen==seen);
  }
  loop();off();
  assert(App::ctrl.idle() && !strcmp(App::ctrl.reason,"DONE"));
}
static void startLoader(){
  usbCmd('L');steps(12);assert(duty[21] && !duty[36] && reference.loadSeen);
}
static string receive(int fd){
  string line;
  for(int i=0;i<16;i++){
    char bytes[1200];
    int n=recv(fd,bytes,sizeof(bytes),MSG_DONTWAIT);
    if(n>0){
      line.append(bytes,n);
      if(line.back()=='\n')return line;
    }else assert(n<0 && Radio::Link::again());
    loop();
  }
  assert(false);return {};
}
static string request(int fd,const string &op){
  auto &r=App::radio;
  char tag[65];
  string body=to_string(r.client.seq+1)+" "+to_string(r.client.stamp)+" "+op;
  assert(r.client.sign(r.store.config,'C',body.c_str(),tag));
  const string msg=body+" "+tag+"\n";
  assert(send(fd,msg.c_str(),msg.size(),0)==ssize_t(msg.size()));
  const string line=receive(fd);
  const auto sep=line.rfind(' ');
  assert(sep!=string::npos && sep<Radio::MAX_REPLY && line.size()<=1200);
  body=line.substr(0,sep);
  assert(r.client.sign(r.store.config,'S',body.c_str(),tag));
  assert(line.substr(sep+1)==string(tag)+"\n");
  assert(body.find("\"ok\":true")!=string::npos);
  return body;
}
static void radioHandoff(){
  // Begin with a pending observation that originated on simulated USB.
  gpio_set_level(35,0);steps(600);
  assert(App::radio.active && reference.loadSeen && reference.net()==45);
  int fd[2];
  assert(socketpair(AF_UNIX,SOCK_STREAM,0,fd)==0);
  plugPeer(fd[0]);
  assert(receive(fd[1]).find("V22M1 ")==0);
  auto pending=request(fd[1],"STATUS");
  assert(pending.find("\"load_total\":45,")!=string::npos);
  assert(pending.find("\"load_seen\":true")!=string::npos);
  auto event=request(fd[1],"RELEASE");
  assert(event.find("\"jump_id\":3,")!=string::npos);
  assert(event.find("\"jump_counts\":45,\"load_seen\":false")!=string::npos);
  request(fd[1],"STOP");off();
  ticks[1]-=30;steps(180);
  request(fd[1],"STATUS");
  assert(Radio::parseOp("ZERO")==Radio::Op::NONE);
  const auto lock=request(fd[1],"LOCK");
  assert(lock.find("\"load_total\":15,")!=string::npos);
  for(int i=0;i<9;i++){steps(95);request(fd[1],"PING");}
  auto zero=request(fd[1],"STATUS");off();
  assert(zero.find("\"load_total\":0,")!=string::npos && reference.jump.counts==45);
  // Exercise both wire formats with the full signed int32 difference,
  // maximum-width IDs and timestamps, and large signed sensor readings.
  now=uint64_t(UINT32_MAX)*1000;
  App::state.ms=UINT32_MAX;
  App::state.ticks[0]=App::state.ticks[1]=ticks[1]=INT_MIN;
  App::frame={UINT32_MAX,-32,-32,-32,-2294,-2294,-2294};
  App::session=App::radio.client.seq=App::attitude.epoch=UINT32_MAX;
  App::attitude.up=App::attitude.ref={-0.5f,-0.5f,-0.5f};
  reference.zero=INT_MAX;reference.last=INT_MIN;
  reference.jump.id=UINT32_MAX-1;reference.loadSeen=true;
  reference.released(UINT32_MAX);
  check("-4294967295",UINT32_MAX,UINT32_MAX,"-4294967295",false);
  assert(App::respond(false));
  auto line=receive(fd[1]);
  assert(line.find("\"jump_counts\":-4294967295,")!=string::npos);
  assert(line.find("\"load_total\":-4294967295,")!=string::npos);
  // Reserve another 64 bytes for the longest reason, run IDs/deltas and timers.
  assert(Serial.out.back().size()+64<256);
  assert(line.size()+64<Radio::MAX_REPLY && line.size()+64<1200);
  printf("PASS wide counts and timestamps, USB %zu bytes, signed Wi-Fi %zu bytes before reserved headroom\n",
         Serial.out.back().size(),line.size());
  reference.loadSeen=true;
  reference.released(0);
  assert(reference.jump.id==1 && reference.jump.ms==0);
  App::radio.stop();close(fd[1]);
}
int main(){
  pairBoard();
  level[3]=level[35]=1;
  setup();ticks[1]=1000;loop();off();
  check("x",0,0,"x",false);
  usbCmd('R');check("x",0,0,"x",false);stop();
  steps(900); // No power-on or delayed zero
  sendUSB("Z "+to_string(App::session)+" "+to_string(millis())+" 99","ACK 0 REJECT");
  pulse('P');pulse('C');pulse('R');
  check("x",0,0,"x",false);
  usbCmd('H');steps(230);off(); // watchdog abort
  assert(App::ctrl.locked && !strcmp(App::ctrl.reason,"LINK"));
  stop();check("x",0,0,"x",false);
  ledcFail=true;usbCmd('H',false);off();ledcFail=false;stop();
  check("x",0,0,"x",false);
  pulse('H',true);steps(220);check("x",0,0,"x",false);
  pulse('H');check("0",0,0,"x",false);
  assert(reference.zero==1001 && ticks[1]==1001);
  ++ticks[1];steps(180);check("1",0,0,"x",false);
  pulse('C');pulse('P');check("1",0,0,"x",false);
  pulse('H',true);steps(210);check("x",0,0,"x",false);
  pulse('H');check("0",0,0,"x",false);
  puts("PASS no boot or delayed zero, retired Z, 800 ms Lock only, stable last 150 ms, abort, write fault and other servo positions");
  usbCmd('L');stop(); // the wake interval alone is insufficient
  ledcFail=true;usbCmd('L');steps(15);off();ledcFail=false;stop();
  usbCmd('R');check("0",0,0,"x",false);stop();

  startLoader();ticks[1]-=90;
  usbCmd('R',false);usbCmd('H',false);check("-90",0,0,"x",true);
  sendUSB("STOPL","ACK 0 STOPL");off();
  ticks[1]-=11;loop();steps(170);
  ticks[1]+=2;loop();off();
  assert(App::ctrl.axis(Bench::Loader).delta==-101);
  check("-99",0,0,"x",true);
  startLoader();assert(App::ctrl.axis(Bench::Loader).delta==0);
  ticks[1]-=8;stop();ticks[1]-=1;loop();stop();
  App::attitude.invalidate();
  check("-108",0,0,"x",true);
  ledcFail=true;usbCmd('R',false);off();ledcFail=false;
  check("-108",0,0,"x",true);stop();
  usbCmd('H');usbCmd('R',false);stop();
  ticks[1]-=1;const uint32_t first=usbCmd('R');
  check("-109",1,first,"-109",false);
  ticks[1]+=110;loop();check("1",1,first,"-109",false);
  stop();usbCmd('R');stop();
  check("1",1,first,"-109",false);
  puts("PASS USB interrupted starts, signed coast/reversal, restart, release failure, repeat and post-release unwind");

  pulse('H');check("0",1,first,"-109",false);
  startLoader();ticks[1]-=21;steps(135);off();
  assert(App::ctrl.locked && !strcmp(App::ctrl.reason,"LSTALL"));
  usbCmd('R',false);stop();check("-21",1,first,"-109",true);
  App::encoder=false;usbCmd('H',false);off();App::encoder=true;loop();
  check("x",1,first,"-109",true);
  const uint32_t second=usbCmd('R');stop();
  check("x",2,second,"x",false);
  steps(170);pulse('H');off();
  ticks[1]+=150001;loop();check("x",2,second,"x",false);
  steps(170);pulse('H');off();
  startLoader();ticks[1]+=90000;stop();
  startLoader();ticks[1]+=90000;stop();
  check("180000",2,second,"x",true); // valid across multiple shorter runs
  startLoader();ticks[1]+=95000;loop();ticks[1]+=60000;loop();off();
  assert(App::ctrl.locked && !strcmp(App::ctrl.reason,"ENCODER"));
  stop();check("x",2,second,"x",true);
  steps(170);pulse('H');off();
  startLoader();ticks[1]+=17;stop();steps(165);
  pulse('H');off();usbCmd('R');stop();
  check("0",2,second,"x",false);
  startLoader();ticks[1]+=45;stop();check("45",2,second,"x",true);
  puts("PASS interrupted load, encoder loss, discontinuity, new Lock reference and invalid observation handling");

  radioHandoff();
  puts("PASS pending USB load observed over signed Wi-Fi and frozen counts retained through 80-degree Lock");
}

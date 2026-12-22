// Host-only logic test. Hardware APIs are in-memory stubs. Each process runs one scenario.
// This is an observability test, not a model of actual motor torque or nFAULT timing.
#include "Arduino.h"
#include "../../Jumper/V22_Manual_Link/V22_Manual_Link.ino"
#include <iomanip>
#include <iostream>
using std::string;
int main(int argc,char** argv){
    assert(argc==3);
    bool wheel=string(argv[1])=="wheel";
    unsigned ch=wheel?0:1, out=wheel?41:21;
    string trial=argv[2];
    level[3]=level[35]=1;
    sensorMv=1836;
    // Reproduce a short nFAULT transition during wake in the relevant test only.
    pulseFault=trial=="brief_wake"||trial=="held_fault";
    holdFault=trial=="held_fault";
    ledcFail=trial=="write_failed";
    setup();loop();
    assert(App::capable() && !level[8] && !duty[out]);
    uint32_t start=millis();
    auto send=[&](string op){Serial.send(op+" 43 "+std::to_string(millis())+" 15");};
    send(wheel?"W":"L");
    uint32_t highSteps=0,cmdSteps=0,enableSteps=0,bridgeSteps=0;
    while(millis()-start<300){
        unsigned dt=millis()-start;
        if(dt && dt%50==0) send("K");
        if(dt>=4 && trial=="mcu_sleep_low")level[8]=0;
        if(dt>=18 && trial=="fault_in_run")gpio_set_level(3,0);
        loop();
        assert(!duty[36] && !duty[wheel?21:41]);
        // Digital abstraction of the path beyond the MCU. Downstream states are assumptions.
        bool enabled=level[8] && trial!="sleep_open";
        bool atBridge=enabled && duty[out] && trial!="pwm_open";
        highSteps+=!!level[8];cmdSteps+=!!duty[out];enableSteps+=enabled;bridgeSteps+=atBridge;
        if(atBridge && trial!="insufficient" && dt%5==0){
            if(trial!="few_counts"||ticks[ch]<3)ticks[ch]++;
        }
        if(App::ctrl.locked)break;
    }
    string result=App::ctrl.reason,expected;
    if(trial=="mcu_sleep_low"||trial=="write_failed")expected="IO";
    else if(trial=="held_fault"||trial=="fault_in_run")expected="DRIVER";
    else if(trial=="brief_wake"||trial=="progress")expected="RUN";
    else expected=wheel?"WSTALL":"LSTALL";
    assert(result==expected);
    if(result=="RUN"){assert(ticks[ch]>20 && cmdSteps>260);}
    else assert(!duty[41]&&!duty[21]&&!level[8]&&!duty[36]);
    if(trial=="sleep_open")assert(!enableSteps&&highSteps&&cmdSteps==120);
    if(trial=="pwm_open")assert(enableSteps && !bridgeSteps && cmdSteps==120);
    if(trial=="insufficient")assert(bridgeSteps==120 && !ticks[ch]);
    if(trial=="few_counts")assert(ticks[ch]==3 && cmdSteps>120);
    if(trial=="write_failed"||trial=="mcu_sleep_low"||trial=="held_fault")assert(!cmdSteps);
    std::cout<<argv[1]<<" "<<std::left<<std::setw(15)<<trial<<" "<<std::setw(7)<<result
             <<" elapsed_ms="<<millis()-start<<" pwm_steps="<<cmdSteps<<" count="<<ticks[ch]<<"\n";
}

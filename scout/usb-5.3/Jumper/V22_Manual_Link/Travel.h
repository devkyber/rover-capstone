#pragma once
#include "Control.h"

namespace Measure {
// Pololu 5176: 12 counts already includes all four AB edges, before gearbox.
// Effective drum diameter where the line winds, not the bare motor shaft.
constexpr double LOADER_COUNTS_PER_REV=12.0*986.41;
constexpr double DRUM_MM=5.0;
constexpr double MM_PER_COUNT=3.141592653589793*DRUM_MM/LOADER_COUNTS_PER_REV;
inline double mm(int64_t counts){
  return (counts<0 ? -double(counts) : double(counts))*MM_PER_COUNT;
}

// A successful release command marks an observation, not proof of liftoff.
// Keep the observation independent of later unwinding, re-zeroing or faults.
struct Jump {
  uint32_t id=0,ms=0;
  int64_t counts=0;
  bool valid=false;
};

// The encoder senses line travel. It cannot detect slack or a released latch.
// The operator's 80-degree Lock completes with the mechanism relaxed.
// Only change the offset, never the raw PCNT value or the last jump.
struct Reference {
  int zero=0,last=0;
  uint32_t changed=0;
  bool valid=false, sampled=false, loadSeen=false;
  Jump jump{};
  void observe(const Bench::Input &s){
    if(!s.encOK){valid=sampled=false;return;}
    const int n=s.ticks[Bench::Loader];
    if(!sampled || n!=last){
      if(sampled && (int64_t(n)-last>150000 || int64_t(n)-last< -150000))valid=false;
      changed=s.ms;
    }
    sampled=true;last=n;
  }
  void lockCompleted(const Bench::Input &s,const Bench::Control &ctrl){
    // Never defer a failed reference to a later idle sample. That sample
    // might already belong to the next loading cycle.
    loadSeen=false;
    valid=sampled && s.encOK && ctrl.idle() && !ctrl.axis(Bench::Loader).coasting &&
          s.ms-changed>=Bench::COAST_MS;
    if(valid)zero=last;
  }
  int64_t net()const{return int64_t(last)-zero;}
  double total()const{return mm(net());}
  void released(uint32_t now){
    if(!loadSeen)return;
    if(++jump.id==0)++jump.id; // zero always means no observation yet
    jump.ms=now;
    jump.valid=valid;
    jump.counts=valid ? net() : 0;
    loadSeen=false;
  }
};
} // namespace Measure

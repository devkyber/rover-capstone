#pragma once
#include "Onboard.h"
#include <stdarg.h>

namespace Onboard {
// Only firmware-defined, constant ASCII labels are formatted as strings.
// All geometry is copied from ESP RAM. No device lock while formatting.
struct Writer {
  char *buf;
  size_t capacity,pos;
  bool ok;
  Writer(char *out,size_t len,int used):buf(out),capacity(len),pos(used),
    ok(used>0 && size_t(used)<len){}
  void add(const char *fmt,...) __attribute__((format(printf,2,3))){
    if(!ok)return;
    va_list ap;va_start(ap,fmt);
    int n=vsnprintf(buf+pos,capacity-pos,fmt,ap);
    va_end(ap);
    if(n<0 || size_t(n)>=capacity-pos){ok=false;return;}
    pos+=size_t(n);
  }
  static const char *flag(bool b){return b?"true":"false";}
  void opt(bool valid,double value){
    if(valid && isfinite(value))add("%.8g",value);
    else add("null");
  }
  void flight(const Prediction& p,bool path){
    if(!p.valid){add("null");return;}
    add("{\"mode\":\"%s\",\"jump_id\":%u,\"ms\":%u,\"launch_heading_deg\":%.8g,"
        "\"elevation_deg\":%.8g,\"compression_mm\":%.8g,\"stored_j\":%.8g,"
        "\"kinetic_j\":%.8g,\"speed_m_s\":%.8g,\"start_xy_m\":[%.8g,%.8g],"
        "\"landing_xy_m\":[%.8g,%.8g],\"range_m\":%.8g,\"from_origin_m\":%.8g,"
        "\"height_m\":%.8g,\"duration_s\":%.8g,\"bearing_deg\":",
        p.frozen?"jump":"preview",unsigned(p.id),unsigned(p.ms),p.az,p.el,p.mm,p.j,
        p.kinetic,p.v,p.x0,p.y0,p.x,p.y,p.range,p.radius,p.h,p.t);
    opt(p.bearingValid,p.bearing);
    if(path){
      add(",\"path_xyz_m\":[");
      for(unsigned i=0;i<33 && ok;++i){
        const auto &a=p.path[i];
        add("%s[%.7g,%.7g,%.7g]",i?",":"",a[0],a[1],a[2]);
      }
      add("]");
    }
    add("}");
  }
  bool finish(const Snapshot& s,int history){
    add(",\"onboard\":{\"boot_id\":%u,\"ms\":%u,\"history\":%s,\"history_count\":%u,"
        "\"pose\":{\"state\":\"%s\",\"still\":%s,\"can_forward\":%s,\"heading_deg\":",
        unsigned(s.boot),unsigned(s.ms),flag(history>=0),s.historyCount,s.status,flag(s.still),flag(s.can));
    opt(s.hasAz,s.az);
    add(",\"elevation_deg\":");opt(s.hasEl,s.el);
    add(",\"calibration_remaining_s\":");opt(s.cal,s.left);
    add("},\"state\":{\"phase\":\"%s\",\"motion\":\"%s\"},"
        "\"mass_g\":%.8g,\"efficiency\":%.8g,\"compression_mm\":",
        s.phase,s.motion,LocalFlight::massG,LocalFlight::efficiency);
    opt(s.hasMM,s.mm);
    add(",\"stored_j\":");opt(s.hasJ,s.j);
    add(",\"prediction_status\":\"%s\",\"flight\":",s.prediction);
    flight(s.current,true);
    add(",\"last_jump\":");flight(s.last,false);
    add("}}");
    return ok;
  }
};
} // namespace Onboard

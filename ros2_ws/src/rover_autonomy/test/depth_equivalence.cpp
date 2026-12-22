#include "depth_pipeline.hpp"
#include "depth_occlusion.hpp"
#include "depth_trace.hpp"
#include <utility>

#include <chrono>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <string>

using namespace rover_autonomy::depth;

namespace {
Pose pose(std::istream & in)
{
  Pose p;
  for (int i = 0; i < 3; ++i) {
    for (int j = 0; j < 3; ++j) {in >> p.rotation(i,j);}
  }
  for (int i = 0; i < 3; ++i) {in >> p.translation[i];}
  return p;
}

template<class Values> void output(const char * name, const Values & values)
{
  std::cout << name;
  for (const auto & value : values) {
    for (const auto & coordinate : value) {std::cout << ' ' << coordinate;}
  }
  std::cout << '\n';
}

void run(std::istream & in, bool cuda)
{
  Config cfg;
  int obstacle_frames;
  XY footprint;
  in >> obstacle_frames >> footprint.x() >> footprint.y();
  cfg.configure([&](const char * name, auto value) {
    std::string key;
    in >> key >> value;
    if (key != name || !in) {throw std::runtime_error("bad config field " + key);}
    return value;
  });
  Pipeline pipeline(cfg,obstacle_frames,footprint,cuda);
  SelfGeometry self;
  SteeringHistory steering;
  Pose self_pose, scan_self;
  int64_t steering_age = 250000000;
  double lag = 0.;
  bool audit = false, compact = false;
  int64_t source_ns = 0;
  std::vector<std::array<double,4>> vacancy;
  const auto removals = [&](const Locations & before, double stamp, double source) {
    Keys remaining;
    for (const auto & p : pipeline.memory().snapshot()) {remaining.insert(cell(p,cfg.voxel));}
    for (const auto & p : before) {
      if (!remaining.count(cell(p,cfg.voxel))) {vacancy.push_back({p.x(),p.y(),stamp,source});}
    }
  };
  std::cout << std::setprecision(17);
  std::string type;
  while (in >> type) {
    if (type == "audit_vacancy") {
      audit = true;
    } else if (type == "source_ns") {
      in >> source_ns;
    } else if (type == "compact") {
      compact = true;
    } else if (type == "self_geometry" || type == "self_geometry_limits") {
      size_t count;
      in >> count >> self.radius >> self.half_width >> self.module_radius >> steering_age;
      if (count > 4) {throw std::runtime_error("invalid wheel count");}
      self.wheels.resize(count);
      for (auto & w : self.wheels) {
        in >> w.name >> w.x >> w.y >> w.offset;
        if (type == "self_geometry_limits") {in >> w.min_deg >> w.max_deg;}
      }
    } else if (type == "steering_lag") {
      in >> lag;
    } else if (type == "steering" || type == "steering_rates") {
      int64_t stamp; SteeringDegrees angles;
      in >> stamp; for (auto & angle : angles) {in >> angle;}
      SteeringDegrees rates{};
      if (type == "steering_rates") {for (auto & rate : rates) {in >> rate;}}
      steering.update(stamp,angles,rates);
    } else if (type == "steering_missing") {
      steering.clear();
    } else if (type == "self_pose") {
      self_pose = pose(in);
    } else if (type == "scan_self") {
      scan_self = pose(in);
    } else if (type == "advance") {
      double stamp; in >> stamp;
      pipeline.memory().advance_without_camera(stamp,pose(in));
      pipeline.memory().expire(stamp);
    } else if (type == "snapshot") {
      output("snapshot",pipeline.memory().snapshot());
    } else if (type == "reset") {
      pipeline.reset_confirmation();
    } else if (type == "scan") {
      size_t count;
      std::vector<float> samples;
      Scan scan{0.,0.,0.,0.,0.,samples,{}};
      scan.source_ns = std::exchange(source_ns,0);
      in >> scan.stamp >> scan.angle_min >> scan.increment >> scan.min_range >> scan.max_range >> count;
      scan.pose = pose(in);
      samples.resize(count);
      for (auto & range : samples) {
        std::string value;
        in >> value;
        range = std::stof(value);
      }
      const auto ts = int64_t(std::llround(scan.stamp*1.e9));
      const auto held = steering.held(ts,steering_age,lag,self_steering_accel_deg_s2);
      scan.self = held ? self.model(scan_self,*held) : self.model(scan_self,steering.at(ts,steering_age));
      const auto before = audit ? pipeline.memory().snapshot() : Locations{};
      pipeline.memory().clear_scan(scan);
      if (audit) {removals(before,scan.stamp,2.);}
    } else if (type == "yaw") {
      double stamp;
      std::string rate;
      in >> stamp >> rate;
      pipeline.memory().add_yaw(stamp,Eigen::Quaterniond::Identity(),0.,std::stod(rate));
    } else if (type == "frame") {
      Capture capture{};
      capture.source_ns = std::exchange(source_ns,0);
      auto & img = capture.image;
      auto & k = capture.intrinsics;
      bool laser_available;
      std::string path;
      in >> capture.stamp >> img.width >> img.height >> img.step >> img.floating >> img.big_endian >>
        img.scale >> k.fx >> k.fy >> k.cx >> k.cy >> laser_available >> std::quoted(path);
      capture.camera = pose(in);
      capture.base = pose(in);
      const auto ts = int64_t(std::llround(capture.stamp*1.e9));
      const auto held = steering.held(ts,steering_age,lag,self_steering_accel_deg_s2);
      capture.self = held ? self.model(self_pose,*held) : self.model(self_pose,steering.at(ts,steering_age));
      const auto laser = laser_available ? std::optional<Pose>(pose(in)) : std::nullopt;
      std::ifstream pixels(path,std::ios::binary);
      auto buffer = std::make_shared<std::vector<uint8_t>>(
        std::istreambuf_iterator<char>(pixels),std::istreambuf_iterator<char>());
      img.data = std::shared_ptr<const uint8_t>(buffer,buffer->data());
      if (!img.valid(buffer->size()) || !k.valid() || !in) {throw std::runtime_error("invalid replay frame");}
      const auto start = std::chrono::steady_clock::now();
      const auto before = audit ? pipeline.memory().snapshot() : Locations{};
      const auto r = pipeline.update(capture,[&]() {return laser;});
      if (audit) {removals(before,capture.stamp,1.);}
      const auto elapsed = std::chrono::duration<double,std::milli>(std::chrono::steady_clock::now()-start);
      const auto & e = r.evidence;
      if (audit) {
        output("floor_views",pipeline.memory().inspect_floor(capture,e));
        size_t total = 0, masked = 0, valid = 0, valid_masked = 0;
        for (int v = 0; v < img.height; v += cfg.decimation) {
          for (int u = 0; u < img.width; u += cfg.decimation) {
            ++total;
            masked += capture.occluded(u,v,cfg.max_range);
            const double z = img.raw(u,v)*img.scale;
            const double x = (u-k.cx)/k.fx, y = (v-k.cy)/k.fy;
            if (z >= cfg.min_range && z*z*(1+x*x+y*y) <= cfg.max_range*cfg.max_range) {
              ++valid; valid_masked += capture.occluded(u,v,z);
            }
          }
        }
        std::cout << "mask_counts " << masked << ' ' << total << ' ' << valid_masked << ' ' << valid << '\n';
      }
      std::cout << "frame " << capture.stamp << ' ' << pipeline.backend() << ' ' << elapsed.count() << '\n';
      if (!compact) {
      std::cout << "patch " << r.patch.width << ' ' << r.patch.height << ' ' << r.patch.x << ' ' << r.patch.y;
      for (auto i : r.patch.values) {std::cout << ' ' << int(i);}
      std::cout << '\n';
      std::cout << "counts " << e.points.size() << ' ' << e.elevated.size() << ' ' << e.crossings.size() << '\n';
      output("plane",Points{e.reference.plane});
      output("fit",e.reference.fitted ? Points{*e.reference.fitted} : Points{});
      output("obstacles",r.obstacles);
      output("drops",r.drops);
      output("low_marks",r.low_marks);
      output("floor",r.floor);
      output("clear",e.clear);
      output("obstacle_points",e.obstacles);
      output("floor_points",e.floor);
      output("lips",e.lips);
      output("crests",e.crests);
      }
      output("guard",r.guard.braking.points);
      output("guard_keys",r.guard.braking.keys);
      output("collision",r.guard.measured.points);
      output("collision_keys",r.guard.measured.keys);
      output("objects",pipeline.memory().snapshot());
      output("drop_lips",pipeline.memory().drop_snapshot());
      output("caution",r.caution);
      output("candidates",pipeline.memory().candidates(r.guard.braking.keys,capture.stamp));
      if (audit) {
        output("vacancy",vacancy);
        vacancy.clear();
        auto & trace = pipeline.memory().trace;
        std::cout << "memory_trace " << memory_report(trace,cfg.voxel).dump() << '\n';
        trace.reset_window();
      }
      std::cout << "end\n";
    } else {
      throw std::runtime_error("unexpected replay event " + type);
    }
  }
}
}  // namespace

int main(int argc, char ** argv)
{
  try {
    if (argc != 3) {throw std::runtime_error("usage: depth_equivalence event_file cpu|cuda");}
    std::ifstream in(argv[1]);
    if (!in) {throw std::runtime_error("could not open event file");}
    run(in,std::string(argv[2]) == "cuda");
  } catch (const std::exception & e) {
    std::cerr << e.what() << '\n';
    return 1;
  }
}

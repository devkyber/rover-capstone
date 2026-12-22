#include "depth_occlusion.hpp"
#include "depth_memory.hpp"
#include "depth_pipeline.hpp"
#include "depth_pose.hpp"
#include "depth_trace.hpp"
#include "recovery_terrain.hpp"

#include <iostream>
#include <limits>

using namespace rover_autonomy::depth;

namespace {
void expect(bool value, const char * why)
{
  if (!value) {throw std::runtime_error(why);}
}

Capture frame(double stamp, double face = 1.)
{
  Capture f{};
  f.stamp = stamp;
  f.intrinsics = {200.,200.,159.5,119.5};
  f.base.translation.z() = .1;
  f.camera.rotation << 0.,0.,1., -face,0.,0., 0.,-face,0.;
  f.camera.translation.x() = .21;
  auto data = std::make_shared<std::vector<float>>(320*240,3.f);
  for (int v = 0; v < 240; ++v) {
    const double down = face*(v-f.intrinsics.cy)/f.intrinsics.fy;
    for (int u = 0; u < 320; ++u) {
      if (down > 0) {(*data)[v*320+u] = float(std::min(3.,.1/down));}
    }
  }
  f.image = {std::shared_ptr<const uint8_t>(data,reinterpret_cast<const uint8_t *>(data->data())),
    320,240,320*4,true,false,1.};
  return f;
}

Evidence floor()
{
  Evidence e{};
  e.reference = {XYZ(0.,0.,-.1),XYZ(0.,0.,-.1),XYZ(0.,0.,-.1),true};
  return e;
}

void mark(RetainedObjects & memory, Capture f, double top)
{
  auto e = floor();
  e.obstacles = {XYZ(.825,.025,-.07),XYZ(.825,.025,top)};
  memory.update(f,e,e.obstacles,{XY(.825,.025)},{});
  expect(memory.snapshot().size() == 1,"measured hazard retained immediately");
}

void trace_cases(double face)
{
  Config cfg;
  RetainedObjects memory(cfg,XY::Zero());
  constexpr int64_t epoch = 1797361450391177979LL;
  const auto capture = [face](int tick) {
    auto f = frame(1.+.1*tick,face);
    f.source_ns = epoch+tick*100000000LL;
    return f;
  };
  mark(memory,capture(0),.14);
  memory.update(capture(1),floor(),{},{},{});
  const auto initial = memory_report(memory.trace,cfg.voxel);
  const auto & first = initial.at("marks").at("samples").at(0);
  expect(first.at("low_mm").at(2)==30 && first.at("high_mm").at(2)==240 &&
    first.at("source_ns")==epoch,"mark keeps odometry witnesses and exact source");
  expect(initial.at("reviews").at("samples").at(0).at("action")=="floor_vote","first floor vote");
  memory.trace.reset_window();
  memory.update(capture(2),floor(),{},{},{});
  const auto after = memory_report(memory.trace,cfg.voxel);
  const auto & removed = after.at("withdrawals").at("samples").at(0);
  expect(removed.at("action")=="floor_clear" && removed.at("source_ns")==capture(2).source_ns &&
    removed.at("prior_ns")==capture(1).source_ns && after.at("sequence")>initial.at("sequence"),
    "both source stamps survive reporting between exposures");

  mark(memory,capture(3),.14);
  Pose laser; laser.translation.z()=.19;
  std::vector<float> ranges(721,3.f);
  for (int tick : {4,5}) {
    auto f = capture(tick);
    memory.clear_scan({f.stamp,-pi,2*pi/720.,.03,6.,ranges,laser,{},f.source_ns+17});
  }
  const auto scans = memory_report(memory.trace,cfg.voxel);
  const auto & scan = scans.at("withdrawals").at("samples").at(1);
  expect(scan.at("action")=="scan_clear" && scan.at("prior_ns")==capture(4).source_ns+17 &&
    scan.at("source_ns")==capture(5).source_ns+17,"scan pairs use scan headers");

  const XYZ lip(.825,0.,-.1);
  memory.update(capture(6),floor(),{},{},{lip});
  auto bridge = floor();
  for (int i=0; i<3; ++i) {
    for (int j=-1; j<=1; ++j) {bridge.floor.push_back(lip+XYZ(i*cfg.voxel,j*.01,0.));}
  }
  memory.update(capture(7),bridge,{},{},{});
  memory.update(capture(8),floor(),{},{},{});
  memory.update(capture(9),bridge,{},{},{});
  expect(!memory.drop_snapshot().empty(),"missing bridge breaks the pair");
  memory.update(capture(10),bridge,{},{},{});
  const auto lips = memory_report(memory.trace,cfg.voxel);
  const auto & log = lips.at("lips").at("samples");
  expect(memory.drop_snapshot().empty() && log.at(2).at("action")=="bridge_broken" &&
    log.at(4).at("action")=="bridge_clear" && log.at(4).at("prior_ns")==capture(9).source_ns &&
    log.at(4).at("direction_xy").at(0)==1.,"bridge direction and actual consecutive pair");
  expect(lips.at("bridge_rejections").at("samples").at(0).at("reason")=="no_floor",
    "missing floor is distinct from a rejected height");

  RetainedObjects blocked(cfg,XY::Zero());
  blocked.update(capture(0),floor(),{},{},{lip});
  auto tilted = bridge, sparse = bridge, veto = bridge, spread = bridge, step = bridge;
  tilted.floor.front().z() -= .060;
  sparse.floor.pop_back();
  veto.crossings.push_back(lip.head<2>());
  spread.floor[3].z() += .015;
  spread.floor[4].z() -= .015;
  for (int j=6; j<9; ++j) {step.floor[j].z() += .025;}
  blocked.update(capture(1),tilted,{},{},{});
  blocked.update(capture(2),sparse,{},{},{});
  blocked.update(capture(3),veto,{},{},{});
  blocked.update(capture(4),spread,{},{},{});
  blocked.update(capture(5),step,{},{},{});
  const auto failures = memory_report(blocked.trace,cfg.voxel);
  const auto & rows = failures.at("bridge_rejections").at("samples");
  expect(rows.size()==5 && rows.at(0).at("reason")=="height" && rows.at(0).at("delta_mm")==-60 &&
    rows.at(0).at("source_ns")==capture(1).source_ns && rows.at(0).at("limit_mm")==8 &&
    rows.at(1).at("reason")=="samples" && rows.at(1).at("bin")==2 && rows.at(1).at("samples_seen")==2 &&
    rows.at(2).at("reason")=="veto" && !rows.at(2).contains("delta_mm") &&
    rows.at(3).at("reason")=="spread" && rows.at(4).at("reason")=="step",
    "bridge rejection records the first failed check in each capture");
  for (int i=6; i<=22; ++i) {blocked.update(capture(i),tilted,{},{},{});}
  const auto bounded = memory_report(blocked.trace,cfg.voxel);
  expect(bounded.at("bridge_rejections").at("count")==22 &&
    bounded.at("bridge_rejections").at("samples").size()==MemoryTrace::capacity &&
    bounded.at("lips")==failures.at("lips"),"rejections cannot evict lip transitions");
  blocked.trace.reset_window();
  blocked.update(capture(23),bridge,{},{},{});
  expect(!blocked.drop_snapshot().empty() && !memory_report(blocked.trace,cfg.voxel).contains("bridge_rejections"),
    "reset clears diagnostics only");
  blocked.update(capture(24),bridge,{},{},{});
  expect(blocked.drop_snapshot().empty(),"two good exposures still clear a rejected lip");

  auto & trace = memory.trace;
  for (size_t i=0; i<2*MemoryTrace::capacity; ++i) {
    trace.record(MemoryTrace::reviews,"range",{int64_t(i),0},epoch,0,lip,lip,false);
  }
  const auto burst = memory_report(trace,cfg.voxel);
  expect(burst.at("reviews").at("samples").size()==MemoryTrace::capacity &&
    burst.at("reviews").at("count")==2*MemoryTrace::capacity &&
    burst.at("reviews").at("samples").at(0).at("cell").at(0)==MemoryTrace::capacity &&
    burst.at("withdrawals")==scans.at("withdrawals"),"bounded review burst retains withdrawal pairs");
}

// A level surface and a recessed strip, sampled as padded 16-bit optical
// depths. A real floor return and a projected edge can share a voxel.
void origin_cases(double face)
{
  Config cfg;
  cfg.decimation = 4;
  cfg.drop_confirm_frames = 3;
  for (bool pit : {false,true}) {
    Pipeline pipeline(cfg,3,XY::Zero(),false);
    Capture f{};
    f.intrinsics = {384.,384.,320.,240.};
    f.base.translation.z() = cfg.base_height;
    f.camera.translation = XYZ(.21,0.,.004);
    f.camera.rotation << 0.,0.,1., -face,0.,0., 0.,-face,0.;
    f.camera.rotation = Eigen::AngleAxisd(radians(-.9),XYZ::UnitY())*f.camera.rotation;
    const Matrix ground = Eigen::AngleAxisd(.26,XYZ::UnitZ())*
      Eigen::AngleAxisd(radians(1.25),XYZ::UnitY()).toRotationMatrix();
    constexpr int width = 640, height = 480, step = width*2+12;
    auto data = std::make_shared<std::vector<uint8_t>>(height*step);
    auto flat = std::make_shared<std::vector<uint8_t>>(height*step);
    auto sparse = std::make_shared<std::vector<uint8_t>>(height*step);
    auto slot = std::make_shared<std::vector<uint8_t>>(height*step);
    for (int v=0; v<height; ++v) {
      for (int u=0; u<width; ++u) {
        const XYZ ray = ground*f.camera.rotation*XYZ((u-320.)/384.,(v-240.)/384.,1.);
        if (ray.z() >= 0.) {continue;}
        const double h = cfg.base_height+f.camera.translation.z();
        double z = h/-ray.z();
        if (z >= cfg.min_range && z <= cfg.max_range) {
          const int value = int(std::lround(z*1000));
          (*flat)[v*step+2*u] = value & 255;
          (*flat)[v*step+2*u+1] = value >> 8;
          if (v%cfg.decimation == 0 && u%cfg.decimation == 0) {
            (*sparse)[v*step+2*u] = value & 255;
            (*sparse)[v*step+2*u+1] = value >> 8;
          }
        }
        const double side = ray.y() < 0 ? -.22 : .24;
        // Looking nearly parallel to the floor, a 3 cm slot's far
        // wall can be within the normal height band of the floor.
        double slotted = z;
        if (z*ray.x() >= .90 && z*ray.x() < .93 && z*ray.y()/side < 1.) {
          slotted = std::min((h+.31)/-ray.z(),.93/ray.x());
          if (ray.y() != 0.) {slotted = std::min(slotted,side/ray.y());}
        }
        if (slotted >= cfg.min_range && slotted <= cfg.max_range) {
          const int value = int(std::lround(slotted*1000));
          (*slot)[v*step+2*u] = value & 255;
          (*slot)[v*step+2*u+1] = value >> 8;
        }
        if (pit && z*ray.x() >= .85 && z*ray.x() < 2.64 && z*ray.y()/side < 1.) {
          z = std::min((h+.31)/-ray.z(),2.64/ray.x());
          if (ray.y() != 0.) {z = std::min(z,side/ray.y());}
        }
        if (z < cfg.min_range || z > cfg.max_range) {continue;}
        const int mm = int(std::lround(z*1000));
        (*data)[v*step+2*u] = mm & 255;
        (*data)[v*step+2*u+1] = mm >> 8;
      }
    }
    f.image = {std::shared_ptr<const uint8_t>(data,data->data()),width,height,step,false,false,.001};
    for (int i=0; i<4; ++i) {
      f.stamp = 1.+.1*i;
      f.source_ns = 1797361450391177979LL+i*100000000LL;
      auto & trace = pipeline.memory().trace;
      trace.reset_window();
      pipeline.update(f);
      const auto report = memory_report(trace,cfg.voxel);
      if (!pit || i!=2) {
        expect(!report.contains("lip_origins"),"flat, unconfirmed and repeated rays are not births");
        continue;
      }
      bool direct = false, projected = false;
      for (const auto & r : report.at("lip_origins").at("samples")) {
        const int u = r.at("uv")[0], v = r.at("uv")[1];
        expect(u>=0 && u<width && v>=0 && v<height && !(u%4) && !(v%4),"valid sampled pixel");
        const double raw = f.image.raw(u,v);
        const XYZ point = f.camera.world(XYZ((u-320.)/384.,(v-240.)/384.,1.)*(raw*.001));
        expect(r.at("depth_mm")==raw && r.at("source_ns")==f.source_ns,"original ray and exact stamp");
        for (int axis=0; axis<3; ++axis) {
          expect(std::abs(r.at("return_base_mm")[axis].get<double>()-1000*point[axis])<=.501,
            "backproject original depth independently");
        }
        if (r.at("projected").get<bool>()) {
          projected = true;
          expect(r.contains("fitted_plane") && r.at("return_base_mm")!=r.at("lip_base_mm"),
            "virtual edge keeps its deeper witness");
        } else {
          direct = true;
          expect(r.at("return_base_mm")==r.at("lip_base_mm"),"direct lip retains measured point");
        }
      }
      expect(direct && projected,"both measured and projected origins");
    }
    if (!pit) {continue;}
    const auto inspect = [&](const auto & pixels) {
      f.stamp += .1;
      f.source_ns += 100000000;
      f.image.data = std::shared_ptr<const uint8_t>(pixels,pixels->data());
      pipeline.update(f);
      return pipeline.memory().drop_snapshot().size();
    };
    inspect(sparse);
    const auto left = inspect(sparse);
    expect(left > 0,"missing intermediate raw rows do not complete the bridge");
    expect(inspect(slot)==left && inspect(slot)==left,"a far wall does not complete a bridge");
    expect(inspect(flat)==left,"one dense observation is only a vote");
    expect(inspect(sparse)==left,"missing intermediate rows interrupt the pair");
    expect(inspect(flat)==left && inspect(flat)==0,"two full observations complete the bridge");
  }
}

void cases(double face)
{
  origin_cases(face);
  trace_cases(face);
  Config cfg;
  {
    Pipeline pipeline(cfg,3,XY::Zero(),false);
    auto f=frame(1.,face);
    const SelfGeometry enveloped_lens{{{"FL",.21,0.,0.}},.1,.08,.04};
    Pose physical=f.camera;
    physical.rotation.row(1)*=face; physical.rotation.row(2)*=face;
    f.self=enveloped_lens.model(physical,std::nullopt);
    const auto r=pipeline.update(f);
    expect(r.evidence.points.empty() && r.evidence.clear.empty() && r.obstacles.empty() &&
      pipeline.memory().snapshot().empty(),"self-occluded rays neither mark nor supply clearing floor");
  }
  RetainedObjects person(cfg,XY(.255,.27));
  mark(person,frame(1.,face),.14);
  person.update(frame(1.1,face),floor(),{},{},{});
  expect(person.snapshot().size() == 1,"one vacancy exposure is insufficient");
  person.update(frame(1.2,face),floor(),{},{},{});
  expect(person.snapshot().empty(),"walking person clears within 2 s of visible departure");

  RetainedObjects shoe(cfg,XY(.255,.27));
  mark(shoe,frame(1.,face),-.05);
  // A still visible shoe supplies native obstacle support, even with adjacent floor.
  auto occupied = floor(); occupied.obstacles = {XYZ(.825,.025,-.05)};
  for (int i = 1; i < 20; ++i) {shoe.update(frame(1.+i*.1,face),occupied,{},{},{});}
  expect(shoe.snapshot().size() == 1,"shoe left behind remains occupied");
  shoe.expire(1000.);
  Pose moved; moved.translation = XYZ(20.,20.,.1);
  moved.rotation = Eigen::AngleAxisd(2.,XYZ::UnitZ()).toRotationMatrix();
  shoe.advance_without_camera(1001.,moved);
  expect(shoe.snapshot().size() == 1 && shoe.candidates({},1001.).empty(),"registration loss keeps planning occupancy beyond the local inspection radius");
  expect(shoe.exclusions(1001.,Keys{{16,0}},{{{16,0},1000.}}).empty(),
    "reobservation lease cannot suppress blind occupancy");
  Pose returned; returned.translation.z() = .1;
  shoe.advance_without_camera(1001.1,returned);
  expect(!shoe.candidates({},1001.1).empty(),"registration loss preserves inspection targets on return");
  expect(shoe.clouds(false,returned).braking.points.empty() &&
    shoe.clouds(true,returned).measured.points.empty(),"unregistered targets stay in planning and inspection, without exact guard or collision votes");

  RetainedObjects hidden(cfg,XY::Zero());
  mark(hidden,frame(1.,face),-.05);
  const SelfGeometry geometry{{{"FL",.4,0.,0.}},.1,.08,.04};
  for (int i = 1; i <= 15; ++i) {
    auto f = frame(1.+i*.1,face);
    Pose chassis = f.camera;
    chassis.rotation.row(1) *= face; chassis.rotation.row(2) *= face;
    f.self = geometry.model(chassis,std::nullopt);
    hidden.update(f,floor(),{},{},{});
  }
  expect(hidden.snapshot().size() == 1,"occluded floor cannot clear memory on either face");
  hidden.expire(1000.);
  expect(hidden.snapshot().size() == 1,"elapsed time is never a shoe vacancy");

  RetainedObjects turned(cfg,XY(.255,.27));
  mark(turned,frame(1.,face),-.05);
  Pose turn; turn.translation.z()=.1;
  turn.rotation=Eigen::AngleAxisd(.36,XYZ::UnitZ()).toRotationMatrix();
  turned.advance_without_camera(1.1,turn);
  turned.advance_without_camera(1.2,frame(1.2,face).base);
  expect(turned.snapshot().size()==1,"Astra turn and return cannot withdraw planning occupancy");
  turned.update(frame(1.3,face),floor(),{},{},{});
  expect(turned.snapshot().size()==1,"one clear floor exposure after the turn is insufficient");
  turned.update(frame(1.4,face),floor(),{},{},{});
  expect(turned.snapshot().empty(),"two clear floor exposures retire the turned shoe from planning");

  RetainedObjects near_shoe(cfg,XY::Zero());
  mark(near_shoe,frame(1.,face),-.05);
  Pose approach; approach.translation = XYZ(.5,0.,.1);
  near_shoe.advance_without_camera(1.1,approach);
  const auto near_cloud = near_shoe.clouds(false,approach);
  expect(!near_cloud.braking.points.empty() && near_cloud.measured.points.empty(),
    "hidden shoe remains a swept constraint but never an immediate monitor vote");
  rover_autonomy::recovery::Points swept;
  for (auto p : near_cloud.braking.points) {swept.push_back({p.x(),p.y()});}
  const rover_autonomy::recovery::TerrainConfig terrain;
  expect(rover_autonomy::recovery::swept_limit(swept,{.12,0.,0.},{.32,.30},terrain,0.) == 0.,
    "intersecting sweep is blocked");
  expect(rover_autonomy::recovery::swept_limit(swept,{-.12,0.,0.},{.32,.30},terrain,0.) == 1.,
    "a separating command remains free");

  RetainedObjects lip(cfg,XY::Zero());
  auto lip_frame = frame(1.,face);
  lip.update(lip_frame,floor(),{},{},{XYZ(.45,.025,-.1)});
  lip.advance_without_camera(1000.,approach);
  expect(!lip.drop_snapshot().empty() && !lip.clouds(false,approach).braking.points.empty(),
    "drop protection survives a camera gap and registration loss");

  std::vector<float> ranges(721,3.f);
  Pose laser; laser.translation.z() = .19;
  for (int i = 0; i < 3; ++i) {
    shoe.clear_scan({1002.+i*.1,-pi,2*pi/720.,.03,6.,ranges,laser});
    hidden.clear_scan({1002.+i*.1,-pi,2*pi/720.,.03,6.,ranges,laser});
  }
  expect(!shoe.candidates({},1002.2).empty(),"LiDAR alone cannot clear a below-plane shoe inspection target");
  expect(hidden.snapshot().size() == 1,"overhead LiDAR never clears a registered hidden shoe");
  shoe.dirty = false;
  auto reconfirmed = frame(1003.,face);
  mark(shoe,reconfirmed,-.05);
  expect(shoe.dirty && shoe.clouds(true,reconfirmed.base).measured.points.size() == 1,
    "a new confirmed measurement restores registration and replaces both planning snapshots");

  RetainedObjects tall(cfg,XY::Zero());
  mark(tall,frame(1.,face),.14);
  for (int i = 0; i < 2; ++i) {tall.clear_scan({1.1+i*.1,-pi,2*pi/720.,.03,6.,ranges,laser});}
  expect(tall.snapshot().empty(),"two unobstructed LiDAR scans clear a plane-spanning hazard");

  // D800 upright scans span [0, 360) degrees. Put the measured surface
  // on the first ray, the last ray and just below zero (rounds to N).
  const double step = float(2*pi/1800.);
  for (const double yaw : {0.,step,.25*step}) {
    Pose seam = laser;
    seam.translation.y() = .025;
    seam.rotation = Eigen::AngleAxisd(yaw,XYZ::UnitZ()).toRotationMatrix();
    RetainedObjects door(cfg,XY::Zero());
    mark(door,frame(1.,face),.14);
    std::vector<float> ring(1800,3.f);
    auto scan = [&](double stamp) {door.clear_scan({stamp,0.,step,.03,6.,ring,seam});};
    scan(1.1);
    expect(door.snapshot().size() == 1,"one seam crossing is insufficient");
    // A missing neighbour across the seam must invalidate both votes.
    const size_t opposite = yaw == step ? 0 : ring.size()-1;
    ring[opposite] = std::numeric_limits<float>::quiet_NaN();
    scan(1.2);
    ring[opposite] = 3.f;
    scan(1.3);
    expect(door.snapshot().size() == 1,"a missing wrapped beam breaks the vote sequence");
    scan(1.4);
    expect(door.snapshot().empty(),"two complete seam crossings clear a tall hazard");

    RetainedObjects partial(cfg,XY::Zero()), low(cfg,XY::Zero());
    mark(partial,frame(1.,face),.14);
    mark(low,frame(1.,face),-.05);
    std::vector<float> clipped(1799,3.f);
    for (int i = 1; i <= 2; ++i) {
      partial.clear_scan({1.+i*.1,0.,step,.03,6.,clipped,seam});
      low.clear_scan({1.+i*.1,0.,step,.03,6.,ring,seam});
    }
    expect(partial.snapshot().size() == 1,"a partial scan cannot wrap missing bearings");
    expect(low.snapshot().size() == 1,"wrapped beams above a shoe cannot clear it");
  }

  RetainedObjects replacement(cfg,XY::Zero());
  mark(replacement,frame(1.,face),.14);
  mark(replacement,frame(1.1,face),-.05);
  for (int i = 0; i < 3; ++i) {replacement.clear_scan({1.2+i*.1,-pi,2*pi/720.,.03,6.,ranges,laser});}
  expect(replacement.snapshot().size() == 1,"a shoe cannot inherit the departed person's height");

  for (bool raw_only : {false,true}) {
    RetainedObjects unconfirmed(cfg,XY::Zero());
    mark(unconfirmed,frame(1.,face),.14);
    unconfirmed.clear_scan({1.05,-pi,2*pi/720.,.03,6.,ranges,laser});
    auto possible_shoe = floor();
    (raw_only ? possible_shoe.points : possible_shoe.obstacles).push_back(XYZ(.825,.025,-.05));
    // No marks or witnesses: this shoe has NOT passed confirmation.
    unconfirmed.update(frame(1.10,face),possible_shoe,{},{},{});
    for (int i = 0; i < 3; ++i) {
      unconfirmed.clear_scan({1.15+i*.1,-pi,2*pi/720.,.03,6.,ranges,laser});
    }
    expect(unconfirmed.snapshot().size() == 1,"unconfirmed low evidence vetoes old and future scan votes");
    unconfirmed.update(frame(1.4,face),floor(),{},{},{});
    expect(unconfirmed.snapshot().size() == 1,"possible low remnant needs two floor exposures");
    unconfirmed.update(frame(1.5,face),floor(),{},{},{});
    expect(unconfirmed.snapshot().empty(),"measured floor can withdraw the remnant with all guards intact");
  }

  std::vector<float> fine(1801,3.f), conflicting = fine;
  conflicting[915] = .826f;  // 3 degrees: same 5 cm cell, outside the three beams near 1.8 deg.
  RetainedObjects off_beam(cfg,XY::Zero());
  mark(off_beam,frame(1.,face),.14);
  off_beam.clear_scan({1.05,-pi,2*pi/1800.,.03,6.,fine,laser});
  off_beam.clear_scan({1.15,-pi,2*pi/1800.,.03,6.,conflicting,laser});
  expect(off_beam.snapshot().size() == 1,"same-cell endpoint outside three beams vetoes clearing");
  off_beam.clear_scan({1.25,-pi,2*pi/1800.,.03,6.,fine,laser});
  expect(off_beam.snapshot().size() == 1,"conflicting scan resets the earlier vote");
  off_beam.clear_scan({1.35,-pi,2*pi/1800.,.03,6.,fine,laser});
  expect(off_beam.snapshot().empty(),"two new crossing scans can still clear a tall hazard");

  RetainedObjects floor_vote(cfg,XY::Zero());
  mark(floor_vote,frame(1.,face),.14);
  floor_vote.update(frame(1.1,face),floor(),{},{},{});
  floor_vote.clear_scan({1.15,-pi,2*pi/1800.,.03,6.,conflicting,laser});
  floor_vote.update(frame(1.2,face),floor(),{},{},{});
  expect(floor_vote.snapshot().size() == 1,"scan conflict also resets depth floor votes");
  floor_vote.clear_scan({1.25,-pi,2*pi/1800.,.03,6.,fine,laser});
  floor_vote.update(frame(1.3,face),floor(),{},{},{});
  expect(floor_vote.snapshot().size() == 1,"recent scan support did not count as a floor vote");
  floor_vote.update(frame(1.4,face),floor(),{},{},{});
  expect(floor_vote.snapshot().empty(),"fresh floor votes after conflict still clear");

  RetainedObjects blocked_scan(cfg,XY::Zero());
  mark(blocked_scan,frame(1.,face),.14);
  SelfGeometry scan_wheel{{{"FL",.4,0.,0.}},.25,.08,.04};
  const auto blockage = scan_wheel.model(laser,std::nullopt);
  for (int i = 0; i < 3; ++i) {
    blocked_scan.clear_scan({1.1+i*.1,-pi,2*pi/720.,.03,6.,ranges,laser,blockage});
  }
  expect(blocked_scan.snapshot().size() == 1,"self-occluded LiDAR rays cannot clear");
}

void occlusion()
{
  const SelfGeometry geometry{{{"FL",0.,0.,.1}},.1,.02,.04};
  Pose eye; eye.translation = XYZ(-.3,0.,0.);
  eye.rotation << 0.,0.,1., 1.,0.,0., 0.,1.,0.;
  const auto turned = geometry.model(eye,SteeringDegrees{-90.,0.,0.,0.});
  const auto straight = geometry.model(eye,SteeringDegrees{});
  const auto sweep = geometry.model(eye,std::nullopt);
  const Sample through{.15f,.16f,1.f};
  expect(self_occluded(through,.4f,turned),"ray through outward tyre blocked");
  expect(self_occluded(through,3.f,turned),"point beyond tyre still occluded: no point mask");
  expect(!self_occluded(through,.05f,turned),"foreground object before tyre preserved");
  expect(!self_occluded(through,3.f,straight),"measured straight steering opens this ray");
  expect(self_occluded(through,3.f,sweep),"startup sweep covers outward steering");
  expect(!self_occluded({.15f,1.f,1.f},3.f,sweep),"ray over tyre remains visible");
  Projection projection{};
  projection.self=turned; projection.scale=1.f; projection.min_z=.05f;
  projection.max_z=4.f; projection.max_range2=100.f;
  const Ray ray{through.x,through.y,1.f+through.x*through.x+through.y*through.y};
  expect(std::isnan(project_pixel(ray,3.f,projection).z),"CPU/CUDA projection rejects the whole occluded ray");
  SteeringHistory history;
  history.update(100,SteeringDegrees{-90.,0.,0.,0.});
  expect(!history.at(99,25),"future steering cannot explain an earlier capture");
  expect(history.at(125,25).has_value(),"fresh capture-time feedback selected");
  expect(!history.at(126,25),"stale feedback selects full sweep");
  history.clear(); expect(!history.at(125,25),"faulted feedback selects full sweep");
  history.update(1000000000,SteeringDegrees{},SteeringDegrees{60.,0.,0.,0.});
  const auto held = history.held(1500000000,250000000,.24);
  expect(held && held->low[0] <= 0. && held->high[0] >= 14.4-1.e-9,
    "stale healthy steering covers the held-target lag trajectory and tail");
  expect(!history.held(2300000000,250000000,.24),"unbounded feedback loss uses legal sweep");
  history.update(900000000,SteeringDegrees{-90.,0.,0.,0.});
  expect(history.at(1000000000,1)->at(0) == 0.,"late feedback cannot replace a newer capture sample");
  history.clear(); expect(!history.held(1500000000,250000000,.24),"fault resets held steering too");
}

void poses()
{
  PoseHistory history;
  Pose a,b; b.translation = XYZ(1.,2.,3.);
  a.rotation = Eigen::AngleAxisd(radians(179.),XYZ::UnitZ()).toRotationMatrix();
  b.rotation = Eigen::AngleAxisd(radians(-179.),XYZ::UnitZ()).toRotationMatrix();
  history.update(1000000000,a); history.update(1100000000,b);
  const auto middle = history.at(1050000000);
  expect(middle && (middle->translation-XYZ(.5,1.,1.5)).norm() < 1.e-9 &&
    middle->rotation(0,0) < -.999,"pose bracket interpolates translation and shortest quaternion arc");
  expect(!history.at(999999999) && !history.at(1100000001),"pose history never extrapolates");
  history.update(1500000000,b);
  expect(!history.at(1200000000),"long odometry gaps cannot register retained marks");
  history.update(1150000000,a);
  expect(history.at(1125000000).has_value(),"late odometry supplies only its bounded bracket");
  expect(!history.update(1100000000,a) && history.at(1100000000)->translation.x() == 1.,
    "duplicate odometry cannot rewrite an already registered timestamp");
  a.translation.x() = infinity;
  expect(!history.update(1600000000,a),"invalid odometry never enters pose history");
}

Capture scene(double stamp, double face, bool hazard)
{
  auto f = frame(stamp,face);
  f.camera.translation.z() = face*.004;
  auto data = std::make_shared<std::vector<float>>(320*240,3.f);
  for (int v = 0; v < 240; ++v) {
    for (int u = 0; u < 320; ++u) {
      const XYZ d = f.camera.rotation*XYZ((u-f.intrinsics.cx)/f.intrinsics.fx,
        (v-f.intrinsics.cy)/f.intrinsics.fy,1.);
      auto & z = (*data)[v*320+u];
      if (d.z() < 0.) {z = float(std::min(3.,(-.1-f.camera.translation.z())/d.z()));}
      float entry = 0.f, exit = z;
      if (hazard && slab(float(f.camera.translation.x()),float(d.x()),.8f,.85f,entry,exit) &&
          slab(float(f.camera.translation.y()),float(d.y()),0.f,.05f,entry,exit) &&
          slab(float(f.camera.translation.z()),float(d.z()),-.1f,-.04f,entry,exit)) {z = entry;}
    }
  }
  f.image.data = std::shared_ptr<const uint8_t>(data,reinterpret_cast<const uint8_t *>(data->data()));
  return f;
}

void vehicle_coverage(double face)
{
  SelfGeometry geometry;
  geometry.radius = self_tyre_radius;
  geometry.half_width = self_tyre_width/2;
  geometry.module_radius = .04;
  SteeringDegrees outward{};
  for (const auto & row : self_wheel_geometry) {
    const auto i = geometry.wheels.size();
    geometry.wheels.push_back({"wheel",row[0],row[1],row[2],row[3],row[4]});
    outward[i] = std::abs(row[3]) > std::abs(row[4]) ? row[3] : row[4];
  }
  const auto f = scene(1.,face,true);
  Pose physical = f.camera;
  physical.rotation.row(1) *= face; physical.rotation.row(2) *= face;
  physical.translation.z() *= face;
  const auto sweep = geometry.model(physical,std::nullopt);
  for (int step = 0; step <= 111; ++step) {
    SteeringDegrees a{};
    for (size_t i = 0; i < geometry.wheels.size(); ++i) {
      const auto & w = geometry.wheels[i];
      a[i] = w.min_deg+(w.max_deg-w.min_deg)*step/111.;
    }
    const auto measured = geometry.model(physical,a);
    for (int v = 0; v < 240; v += 16) {
      for (int u = 0; u < 320; u += 16) {
        const Sample ray{float((u-f.intrinsics.cx)/f.intrinsics.fx),float((v-f.intrinsics.cy)/f.intrinsics.fy),1.f};
        expect(!self_occluded(ray,3.f,measured) || self_occluded(ray,3.f,sweep),
          "fallback includes rays through every legal steering angle, including interval edges");
      }
    }
  }
  for (int state = 0; state < 3; ++state) {
    const auto self = geometry.model(physical,state==2 ? std::nullopt :
      std::optional<SteeringDegrees>(state==0 ? SteeringDegrees{} : outward));
    size_t masked = 0, total = 0;
    for (int v = 0; v < 240; v += 4) {
      for (int u = 0; u < 320; u += 4) {
        ++total;
        masked += self_occluded({float((u-f.intrinsics.cx)/f.intrinsics.fx),
          float((v-f.intrinsics.cy)/f.intrinsics.fy),1.f},4.f,self);
      }
    }
    const double fraction = double(masked)/total;
    std::cout << "coverage face=" << face << " state=" << state << " masked=" << fraction << '\n';
    expect(fraction < (state==0 ? .25 : .95),"vehicle camera retains visible rays; straight steering is not blind");
    Config cfg;
    Pipeline pipeline(cfg,3,XY::Zero(),false);
    for (int i = 0; i < 3; ++i) {
      auto observed = scene(1.+i*.1,face,true); observed.self = self;
      pipeline.update(observed);
    }
    const auto present = [&]() {
      const auto objects = pipeline.memory().snapshot();
      return std::any_of(objects.begin(),objects.end(),[](const auto & p) {
        return (p-XY(.825,.025)).norm() < .08;
      });
    };
    expect(present(),"visible shoe outside tyre shadow is confirmed and retained in every steering state");
    for (int i = 0; i < 2; ++i) {
      auto blind = scene(1.3+i*.1,face,false); blind.self = self;
      // A blackout hides the shoe without spending the registration budget.
      blind.image = frame(1.3+i*.1,face).image;
      auto zeros = std::make_shared<std::vector<float>>(320*240,0.f);
      blind.image.data = std::shared_ptr<const uint8_t>(zeros,reinterpret_cast<const uint8_t *>(zeros->data()));
      pipeline.update(blind);
      expect(present(),"looking away never retires the mark");
      const auto clouds = pipeline.memory().clouds(true,blind.base);
      expect(clouds.measured.points.empty(),"hidden shoe is never a current collision measurement");
      const auto & keys = clouds.braking.keys;
      expect(std::find(keys.begin(),keys.end(),Key{16,0})!=keys.end(),"registered hidden shoe stays in the swept guard");
    }
    for (int i = 0; i < 2; ++i) {
      // The safe view includes fresh straight steering. Missing steering may
      // still hide this floor under the union of legal tyre positions.
      auto visible = scene(1.5+i*.1,face,false);
      visible.self = geometry.model(physical,SteeringDegrees{});
      pipeline.update(visible);
      expect(i==0 ? present() : !present(),
        "safe reobservation withdraws only after two measured floor exposures, without suppressing guards");
    }
  }
}
}

int main()
{
    try {poses(); occlusion(); cases(1.); cases(-1.); vehicle_coverage(1.); vehicle_coverage(-1.);}
  catch (const std::exception & e) {std::cerr << e.what() << '\n'; return 1;}
  std::cout << "S4 vacancy, blind-shoe and ray-occlusion cases passed on both faces\n";
}

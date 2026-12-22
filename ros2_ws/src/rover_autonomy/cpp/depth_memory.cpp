#include "depth_memory.hpp"

#include <iterator>
#include <tuple>

namespace rover_autonomy::depth {
namespace {
int64_t half(int64_t x) { return x / 2 - (x < 0 && x % 2 != 0); }
bool has(const Keys & keys, const Key & key) { return keys.find(key) != keys.end(); }
XY toward_base(const XY & delta, double yaw)
{
  return Eigen::Rotation2Dd(-yaw) * delta;
}

Keys intersection(const Keys & a, const Keys & b)
{
  Keys result;
  std::set_intersection(a.begin(),a.end(),b.begin(),b.end(),std::inserter(result,result.end()));
  return result;
}

std::optional<Key> pixel(const XYZ & p, const Intrinsics & k, const Image & image, double min_z)
{
  if (!(p.z() >= min_z)) {
    return {};
  }
  const double u = std::nearbyint(k.fx*p.x()/std::max(p.z(),.01)+k.cx);
  const double v = std::nearbyint(k.fy*p.y()/std::max(p.z(),.01)+k.cy);
  if (!(u >= 1 && u < image.width-1 && v >= 1 && v < image.height-1)) {
    return {};
  }
  return Key{int64_t(u),int64_t(v)};
}

std::vector<Keys> components(const Keys & cells)
{
  std::map<Key, Keys> buckets;
  for (const auto & k : cells) {buckets[{half(k[0]),half(k[1])}].insert(k);}
  std::vector<Keys> groups;
  while (!buckets.empty()) {
    auto first = buckets.extract(buckets.begin());
    std::vector<Key> stack{first.key()};
    Keys members = std::move(first.mapped());
    while (!stack.empty()) {
      const Key k = stack.back();
      stack.pop_back();
      for (int dx = -1; dx <= 1; ++dx) {
        for (int dy = -1; dy <= 1; ++dy) {
          auto other = buckets.extract(Key{k[0]+dx,k[1]+dy});
          if (other) {
            stack.push_back(other.key());
            members.merge(other.mapped());
          }
        }
      }
    }
    groups.push_back(std::move(members));
  }
  return groups;
}
}  // namespace

RetainedObjects::RetainedObjects(const Config & cfg, const XY & footprint)
: cfg_(cfg), footprint_(footprint), tile_size_(std::max(1.,std::nearbyint(1./cfg.voxel))) {}

void RetainedObjects::add_yaw(double stamp, const Eigen::Quaterniond & q, double wy, double wz)
{
  if (!std::isfinite(stamp) || (!yaw_.empty() && stamp <= yaw_.back().stamp)) {return;}
  const double sr = 2*(q.w()*q.x()+q.y()*q.z());
  const double cr = 1-2*(q.x()*q.x()+q.y()*q.y());
  const double cos_pitch2 = sr*sr+cr*cr;
  const double norm = q.squaredNorm();
  std::optional<double> rate;
  if (norm > .99 && norm < 1.01 && cos_pitch2 >= .64 && std::isfinite(wy) && std::isfinite(wz)) {
    rate = (wy*sr+wz*cr)/cos_pitch2;
  }
  Yaw integral{0,0.};
  if (!yaw_.empty()) {
    const auto & old = yaw_.back();
    integral = old.integral;
    if (!rate || !old.rate || stamp-old.stamp > .10) {
      integral = {integral.first+1, 0.};
    } else {
      integral.second += .5*(*rate+*old.rate)*(stamp-old.stamp);
    }
  }
  yaw_.push_back({stamp,rate,integral});
  if (yaw_.size() > 128) {yaw_.pop_front();}
}

std::optional<RetainedObjects::Yaw> RetainedObjects::yaw_at(double stamp) const
{
  const YawSample * later = nullptr;
  for (auto it = yaw_.rbegin(); it != yaw_.rend(); ++it) {
    if (it->stamp == stamp) {
      return it->rate ? std::optional<Yaw>(it->integral) : std::nullopt;
    }
    if (it->stamp < stamp) {
      if (!later || later->integral.first != it->integral.first || !it->rate || !later->rate) {return {};}
      const double dt = stamp-it->stamp;
      return Yaw{it->integral.first, it->integral.second +
        dt*(*it->rate+.5*dt*(*later->rate-*it->rate)/(later->stamp-it->stamp))};
    }
    later = &*it;
  }
  return {};
}

void RetainedObjects::record_pose(double stamp, const Pose & pose)
{
  if (stamp <= pose_stamp_) {return;}
  const double yaw = std::atan2(pose.rotation(1,0),pose.rotation(0,0));
  if (std::isfinite(pose_stamp_)) {
    const double delta = std::remainder(yaw-pose_yaw_,2*pi);
    travel_ += (pose.translation.head<2>()-pose_xy_).norm();
    turn_ += std::abs(delta);
    signed_turn_ += delta;
  }
  yaw_difference_ = yaw_at(stamp);
  if (yaw_difference_) {yaw_difference_->second -= signed_turn_;}
  pose_stamp_ = stamp;
  pose_xy_ = pose.translation.head<2>();
  pose_yaw_ = yaw;
}

RetainedObjects::Anchor RetainedObjects::anchor(double distance) const
{
  return {travel_,turn_,distance,yaw_difference_};
}

std::array<double,3> RetainedObjects::registration(const Anchor & a) const
{
  const double travel = travel_-a.travel, turn = turn_-a.turn, range = a.distance;
  double yaw = cfg_.odom_heading_drift*travel, budget = cfg_.registration_error_m;
  if (a.yaw && yaw_difference_ && a.yaw->first == yaw_difference_->first) {
    yaw += std::abs(a.yaw->second-yaw_difference_->second);
  } else if (range > horizon) {
    budget *= horizon/range;
  }
  const double independent = cfg_.odom_position_drift*travel+(range+travel)*yaw;
  return {independent+turn*(cfg_.odom_turn_position_drift+(range+travel)*cfg_.odom_turn_heading_drift),
    independent,budget};
}

Key RetainedObjects::tile(const Key & k) const
{
  return {floor_index(double(k[0])/tile_size_),floor_index(double(k[1])/tile_size_)};
}

Keys RetainedObjects::nearby(const XY & eye, double distance) const
{
  const double span = cfg_.voxel*tile_size_;
  const auto low = cell(eye.array()-distance,span), high = cell(eye.array()+distance,span);
  Keys result;
  for (auto i = low[0]; i <= high[0]; ++i) {
    for (auto j = low[1]; j <= high[1]; ++j) {
      const auto it = tiles_.find({i,j});
      if (it != tiles_.end()) {result.insert(it->second.begin(),it->second.end());}
    }
  }
  return result;
}

void RetainedObjects::remove(const Key & k)
{
  if (!cells_.erase(k)) {return;}
  auto it = tiles_.find(tile(k));
  it->second.erase(k);
  if (it->second.empty()) {tiles_.erase(it);}
  expiring_.erase(k);
  turn_holds_.erase(k);
  single_view_.erase(k);
  dirty = withdrawn = true;
}

void RetainedObjects::expire(double stamp)
{
  for (auto it = recently_vacated_.begin(); it != recently_vacated_.end();) {
    if (stamp >= it->second) {it = recently_vacated_.erase(it);} else {++it;}
  }
  // Track deadlines classify motion only. Elapsed time is never vacancy.
}

void RetainedObjects::expire_registration(double stamp)
{
  if (std::abs(stamp-scan_stamp_) < capture_max_age) {
    for (const auto & k : lidar_) {
      const auto it = cells_.find(k);
      if (it == cells_.end()) {continue;}
      auto & c = it->second;
      c.anchor = anchor((centre(k,cfg_.voxel)-pose_xy_).norm());
      if (scan_stamp_ > c.support_stamp) {
        c.support_stamp = scan_stamp_;
        c.passed_under_footprint = false;
      }
      turn_holds_.erase(k);
    }
  }
  if ((footprint_.array() > 0.).all()) {
    for (const auto & k : nearby(pose_xy_,footprint_.norm()+std::sqrt(2.)*cfg_.voxel)) {
      auto & c = cells_.at(k);
      if (c.passed_under_footprint) {continue;}
      for (const auto & p : c.witnesses) {
        if ((toward_base(p.head<2>()-pose_xy_,pose_yaw_).cwiseAbs().array() < footprint_.array()).all()) {
          c.passed_under_footprint = true;
          break;
        }
      }
    }
  }
  for (auto & [k,c] : cells_) {
    const auto [error, independent, budget] = registration(c.anchor);
    const bool registered = c.registered && error <= budget;
    if (registered != c.registered) {
      c.registered = registered;
      // Confidence loss requests another view; it is not vacancy. Planning
      // and moving inspection keep the last confirmed position. The short
      // swept guard still requires a registered position.
    }
  }
  // Out-of-budget positions remain obstacles as well as inspection targets.
  // No timeout, footprint passage or overhead scan proves a shoe's vacancy.
}

void RetainedObjects::advance_without_camera(double stamp, const Pose & pose)
{
  if (stamp > pose_stamp_) {
    record_pose(stamp,pose);
    expire_registration(stamp);
  }
}

void RetainedObjects::clear_scan(const Scan & s)
{
  if (s.stamp <= scan_stamp_) {return;}
  const auto prior_ns = last_scan_ns_;
  last_scan_ns_ = s.source_ns;
  Keys previous;
  if (s.stamp-scan_stamp_ < capture_max_age) {previous.swap(scan_votes_);}
  scan_stamp_ = s.stamp;
  scan_votes_.clear();
  lidar_.clear();
  if (s.ranges.size() < 3 || !(s.increment > 0.) || !std::isfinite(s.increment) ||
      !std::isfinite(s.angle_min) || !std::isfinite(s.min_range) || !std::isfinite(s.max_range)) {
    return;
  }
  const double range = std::min(4.,s.max_range);
  // The D800 grid spans [0, 2*pi). Only that full-circle topology has
  // neighbouring beams across the seam, as in scan_geometry.hpp::upright.
  const size_t n = s.ranges.size();
  const bool circular = std::abs(n*s.increment-2*pi) <= .01*s.increment;
  for (size_t i = 0; i < n; ++i) {
    const double r = s.ranges[i], angle = s.angle_min+s.increment*i;
    if (std::isfinite(r) && r >= s.min_range && r <= range &&
        !self_occluded({float(std::cos(angle)),float(std::sin(angle)),0.f},r,s.self)) {
      lidar_.insert(cell(s.pose.world(XYZ(r*std::cos(angle),r*std::sin(angle),0.)).head<2>(), cfg_.voxel));
    }
  }
  for (const auto & k : nearby(s.pose.translation.head<2>(), range)) {
    auto & c = cells_.at(k);
    // Every endpoint in this cell vetoes vacancy, including endpoints outside
    // the three crossing beams below. A scan hit also breaks floor votes.
    if (has(lidar_,k)) {
      if (c.votes) {trace_cell(MemoryTrace::reviews,"scan_hit",k,c,s.source_ns,last_frame_ns_);}
      c.votes = 0;
      c.last_vote = c.upper_vacant = -infinity;
      continue;
    }
    if (c.seen >= s.stamp) {continue;}
    const XYZ lo = s.pose.local(c.witnesses[0]), hi = s.pose.local(c.witnesses[1]);
    // A measured vertical extent must straddle this capture's laser plane.
    // A shoe entirely below it has no LiDAR vacancy witness, on either face.
    if (c.floor_required || std::abs(s.pose.rotation(2,2)) < .9 ||
        lo.z() > -cfg_.low_mark_margin || hi.z() < cfg_.low_mark_margin) {continue;}
    const XY p = .5*(lo.head<2>()+hi.head<2>());
    const double distance = p.norm();
    double angle = std::fmod(std::atan2(p.y(),p.x())-s.angle_min,2*pi);
    if (angle < 0.) {angle += 2*pi;}
    const double index = std::nearbyint(angle/s.increment);
    if (distance < s.min_range || distance > range ||
        (!circular && (index < 1 || index >= n-1))) {continue;}
    // A bearing just below angle_min can round up to n.
    const size_t i = index == n ? 0 : size_t(index);
    bool past = true, crossed = false;
    for (size_t j : {i == 0 ? n-1 : i-1, i, i+1 == n ? size_t{0} : i+1}) {
      const double beam = s.angle_min+s.increment*j;
      const XYZ direction = s.pose.rotation*XYZ(std::cos(beam),std::sin(beam),0.);
      const XY center = centre(k,cfg_.voxel);
      float entry = 0.f, exit = float(range);
      crossed |= slab(float(s.pose.translation.x()),float(direction.x()),
        float(center.x()-.5*cfg_.voxel+1.e-5),float(center.x()+.5*cfg_.voxel-1.e-5),entry,exit) &&
        slab(float(s.pose.translation.y()),float(direction.y()),
        float(center.y()-.5*cfg_.voxel+1.e-5),float(center.y()+.5*cfg_.voxel-1.e-5),entry,exit) &&
        exit > entry && exit < s.ranges[j];
      past &= std::isfinite(s.ranges[j]) && s.ranges[j] <= s.max_range &&
        s.ranges[j] > distance+2*cfg_.voxel &&
        !self_occluded({float(std::cos(beam)),float(std::sin(beam)),0.f},
          std::min(float(range),s.ranges[j]),s.self);
    }
    if (past && crossed) {
      scan_votes_.insert(k);
      if (has(previous,k)) {
        trace_cell(MemoryTrace::withdrawals,"scan_clear",k,c,s.source_ns,prior_ns);
        remove(k);
      }
    }
  }
}

Keys RetainedObjects::observe(const Capture & f, const Evidence & e, const Points & points,
  const Locations & marks)
{
  if (marks.empty() || points.empty()) {return {};}
  const double voxel = cfg_.voxel;
  Keys marked, faces;
  for (const auto & xy : marks) {marked.insert(cell(xy,voxel));}
  for (const auto & p : e.faces) {faces.insert(cell(f.base.world(p).head<2>(),voxel));}
  struct Interval { XYZ low, high, top; };
  std::map<Key,Interval> measured;
  for (const auto & p : points) {
    const Eigen::Vector2f bin = p.head<2>().cast<float>()/float(voxel);
    if (!has(marked,{floor_index(bin.x()),floor_index(bin.y())})) {continue;}
    const XYZ world = f.base.world(p);
    const Key key = cell(world.head<2>(),voxel);
    auto [it, fresh] = measured.try_emplace(key,Interval{world,world,p});
    if (!fresh) {
      auto & entry = it->second;
      if (world.z() < entry.low.z()) {entry.low = world;}
      if (world.z() >= entry.high.z()) {entry.high = world; entry.top = p;}
    }
  }
  const XY eye = f.eye().translation.head<2>();
  const double stamp = f.stamp;
  Keys seen;
  for (const auto & [key, interval] : measured) {
    seen.insert(key);
    const auto & [low,high,top] = interval;
    auto [it, fresh] = cells_.try_emplace(key);
    auto & previous = it->second;
    if (fresh) {
      tiles_[tile(key)].insert(key);
      dirty = true;
    }
    Cell c;
    c.witnesses = {low,high};
    c.profile = {int64_t(std::nearbyint(low.z()/voxel)),int64_t(std::nearbyint(high.z()/voxel))};
    c.turn_supported = has(faces,key) ||
      (e.reference.gravity_fit &&
       residual(top,f.camera.translation,*e.reference.gravity_fit) > cfg_.climbable_height+cfg_.floor_band) ||
      (!fresh && previous.turn_supported && std::abs(high.z()-previous.witnesses[1].z()) <= cfg_.floor_band);
    if (fresh) {
      single_view_[key] = {eye,low.z(),high.z(),stamp};
    } else {
      auto view = single_view_.find(key);
      if (view != single_view_.end()) {
        const auto & old = view->second;
        if (stamp-old.stamp >= .8 && (old.eye-eye).squaredNorm() >= .25*.25 &&
            high.z() >= old.low-voxel/2 && low.z() <= old.high+voxel/2) {
          single_view_.erase(view);
          c.turn_supported = true;
        }
      }
    }
    c.first = !fresh && stamp-previous.seen <= capture_max_age ? previous.first : stamp;
    c.stable = previous.stable || stamp-c.first >= 1.-1.e-6;
    // Current height replaces old height: a shoe left by a departing person
    // must not inherit that person's permission for LiDAR-plane clearing.
    c.owner = previous.owner;
    c.prior_view = previous.prior_view;
    c.floor_required = previous.floor_required;
    const auto base = f.base.translation.head<2>();
    c.anchor = anchor(std::max((low.head<2>()-base).norm(),(high.head<2>()-base).norm()));
    c.support_stamp = c.seen = stamp;
    if (fresh || !previous.registered) {
      trace_cell(MemoryTrace::marks,fresh ? "mark" : "reacquire",key,c,f.source_ns);
    } else if (previous.votes) {
      trace_cell(MemoryTrace::reviews,"confirmed_hit",key,c,f.source_ns,last_frame_ns_);
    }
    if (!fresh && !previous.registered) {dirty = true;}
    previous = std::move(c);
    turn_holds_.erase(key);
    if (previous.stable) {expiring_.erase(key);}
  }
  return seen;
}

RetainedObjects::Visibility RetainedObjects::visibility(const XYZ & world, const Exposure & view,
  bool partial) const
{
  const auto & f = view.capture;
  const auto & image = f.image;
  const auto & k = f.intrinsics;
  const XYZ optical = view.eye.local(world);
  const auto uv = pixel(optical,k,image,cfg_.min_range);
  if (!uv || optical.z() > cfg_.max_range) {return {};}
  const XYZ plane = view.plane.value_or(XYZ(0.,0.,-cfg_.base_height));
  const XYZ normal = f.camera.rotation.transpose()*XYZ(-plane.x(),-plane.y(),1.);
  const double z = optical.z(), margin = std::max(2*cfg_.voxel,cfg_.noise_k*cfg_.noise_coeff*z*z);
  const double minimum = view.plane ? -cfg_.floor_band : cfg_.floor_support_band();
  int past = 0, absent = 0, front = 0;
  bool center = false;
  for (int dv = -1; dv <= 1; ++dv) {
    for (int du = -1; du <= 1; ++du) {
      const int u = (*uv)[0]+du, v = (*uv)[1]+dv;
      const double measured = image.raw(u,v)*float(image.scale);
      if (f.occluded(u,v,cfg_.max_range)) {continue;}
      const XYZ ray((u-k.cx)/k.fx,(v-k.cy)/k.fy,1.);
      const bool physical = f.camera.translation.z()-plane.z()+measured*normal.dot(ray) >= minimum;
      const bool clear = measured > z+margin && measured <= cfg_.max_range && physical;
      past += clear;
      absent += measured == 0. || !std::isfinite(measured);
      front += measured >= cfg_.min_range && measured < z-margin;
      if (du == 0 && dv == 0) {center = clear;}
    }
  }
  return {past == 9 || (partial && center && past >= 5 && past+absent == 9 &&
    (world.head<2>()-f.base.translation.head<2>()).squaredNorm() > vacancy_radius_*vacancy_radius_),
    front == 9};
}

FloorView RetainedObjects::floor_vacant(const Cell & marked, const Exposure & view, const XYZ & plane,
  bool upper_clear) const
{
  const auto & f = view.capture;
  const auto & k = f.intrinsics;
  const auto & origin = f.camera.translation;
  for (const auto & world : marked.witnesses) {
    XYZ point = f.base.local(world);
    const double height = residual(point,origin,plane);
    if ((point.head<2>()-origin.head<2>()).norm() > cfg_.floor_clear_range) {return FloorView::range;}
    if (height > cfg_.voxel && !upper_clear) {return FloorView::upper_blocked;}
    point.z() -= height;
    const auto uv = pixel(f.camera.local(point),k,f.image,cfg_.min_range);
    if (!uv) {return FloorView::outside_image;}
    const auto target = world.head<2>();
    const Key target_key = cell(target,cfg_.voxel);
    int observed = 0, hidden = 0, valid = 0;
    for (int dv = -1; dv <= 1; ++dv) {
      for (int du = -1; du <= 1; ++du) {
        const int u = (*uv)[0]+du, v = (*uv)[1]+dv;
        if (f.occluded(u,v,cfg_.max_range)) {++hidden; continue;}
        const double measured = f.image.raw(u,v)*f.image.scale;
        if (measured < cfg_.min_range || measured > cfg_.max_range || !std::isfinite(measured)) {continue;}
        ++valid;
        const XYZ base = f.camera.world(measured*XYZ((u-k.cx)/k.fx,(v-k.cy)/k.fy,1.));
        const double res = residual(base,origin,plane), band = cfg_.floor_support_band();
        if (res > band) {return FloorView::raised_return;}
        const XY xy = f.base.world(base).head<2>();
        if (std::abs(res) <= band && cell(xy,cfg_.voxel) == target_key &&
            (xy-target).squaredNorm() <= cfg_.voxel*cfg_.voxel/4) {++observed;}
      }
    }
    if (observed < 2) {
      return hidden ? FloorView::occluded : !valid ? FloorView::missing_returns : FloorView::insufficient_floor;
    }
  }
  return FloorView::clear;
}

std::vector<std::array<double,4>> RetainedObjects::inspect_floor(const Capture & f, const Evidence & e) const
{
  const Exposure view{f,f.eye(),e.reference.fitted};
  std::vector<std::array<double,4>> result;
  for (const auto & [k,c] : cells_) {
    const auto why = !e.reference.observed ? FloorView::unobserved_plane :
      has(native_support_,k) ? FloorView::native_support : drops_.count(k) ? FloorView::drop :
      (std::abs(f.stamp-scan_stamp_) < capture_max_age && has(lidar_,k)) ? FloorView::lidar_support :
      floor_vacant(c,view,e.reference.plane,visibility(c.witnesses[1],view,single_view_.count(k)).past);
    const auto xy = centre(k,cfg_.voxel);
    result.push_back({xy.x(),xy.y(),double(why),double(c.floor_required)});
  }
  return result;
}

void RetainedObjects::motion(double stamp, const Keys & seen, const Keys & vacated, const Keys & upper)
{
  if (component_keys_ != seen) {
    component_keys_ = seen;
    components_ = components(seen);
  }
  const auto & groups = components_;
  if (std::max(groups.size(),tracks_.size()) > 128) {
    tracks_.clear();
    for (const auto & key : seen) {expiring_.erase(key);}
    return;
  }
  Locations centers;
  for (const auto & group : groups) {
    XY sum = XY::Zero();
    for (const auto & k : group) {sum += XY(k[0],k[1]);}
    centers.push_back((sum/group.size())*cfg_.voxel);
  }
  std::vector<Track *> old;
  for (auto & track : tracks_) {
    if (stamp-track.seen <= .45) {old.push_back(&track);}
  }
  std::vector<Track *> matches(groups.size(),nullptr);
  if (!groups.empty() && !old.empty()) {
    Eigen::MatrixXd distance(groups.size(),old.size());
    for (size_t i = 0; i < groups.size(); ++i) {
      for (size_t j = 0; j < old.size(); ++j) {
        distance(i,j) = (centers[i]-old[j]->center).norm();
      }
    }
    for (size_t i = 0; i < groups.size(); ++i) {
      Eigen::Index j, nearest;
      const double best = distance.row(i).minCoeff(&j);
      distance.col(j).minCoeff(&nearest);
      const double gate = .08+1.8*(stamp-old[j]->seen);
      const double size_ratio = double(groups[i].size()+1)/double(old[j]->keys.size()+1);
      if (size_t(nearest) == i && best <= gate && size_ratio >= .5 && size_ratio <= 2. &&
          (distance.row(i).array() < best+cfg_.voxel).count() == 1 &&
          (distance.col(j).array() < best+cfg_.voxel).count() == 1) {
        matches[i] = old[j];
      }
    }
  }
  std::vector<Track> tracks;
  for (size_t i = 0; i < groups.size(); ++i) {
    const auto & keys = groups[i];
    const XY & center = centers[i];
    Track t;
    if (matches[i]) {
      t = std::move(*matches[i]);
      ++t.frames;
    } else {
      t.center = t.anchor = center;
      t.seen = stamp;
      t.identity = next_identity_++;
    }
    Keys sources, upper_sources;
    for (const auto & item : t.recent) {
      const auto & k = item.first;
      if (has(vacated,k)) {sources.insert(k);}
      if (has(upper,k)) {upper_sources.insert(k);}
    }
    if (upper_sources.size() >= 2) {sources.merge(upper_sources);}
    t.vacated |= !sources.empty();
    for (auto it = t.moving_profiles.begin(); it != t.moving_profiles.end();) {
      if (stamp-it->second > 1.2) {it = t.moving_profiles.erase(it);} else {++it;}
    }
    for (const auto & k : sources) {t.moving_profiles[t.profiles.at(k)] = stamp;}
    std::map<Key,std::vector<std::array<int64_t,2>>> shapes;
    for (const auto & [profile, time] : t.moving_profiles) {
      (void)time;
      for (int dx = -1; dx <= 1; ++dx) {
        for (int dy = -1; dy <= 1; ++dy) {
          shapes[{profile[0]+dx,profile[1]+dy}].push_back({profile[2],profile[3]});
        }
      }
    }
    const auto eligible = [&](const Cell & c, const Profile & p) {
      if (c.prior_view == 1) {return true;}
      const auto it = shapes.find({p[0],p[1]});
      return c.prior_view == 0 && it != shapes.end() &&
        std::any_of(it->second.begin(),it->second.end(),[&](const auto & h) {
          return std::abs(p[2]-h[0]) <= 1 && std::abs(p[3]-h[1]) <= 1;
        });
    };
    for (auto it = t.recent.begin(); it != t.recent.end();) {
      if (stamp-it->second > 3.) {
        t.profiles.erase(it->first);
        it = t.recent.erase(it);
      } else {
        ++it;
      }
    }
    const auto cx = int64_t(std::nearbyint(center.x()/cfg_.voxel));
    const auto cy = int64_t(std::nearbyint(center.y()/cfg_.voxel));
    for (const auto & k : keys) {
      auto & c = cells_.at(k);
      t.recent[k] = stamp;
      t.profiles[k] = {k[0]-cx,k[1]-cy,c.profile[0],c.profile[1]};
      if (!c.stable || c.owner < 0) {c.owner = t.identity;}
    }
    if (t.frames >= 3 && t.vacated && (center-t.anchor).norm() >= std::max(.12,2*cfg_.voxel)) {
      t.moving_until = stamp+.65;
      t.anchor = center;
      t.vacated = false;
      for (const auto & [k,time] : t.recent) {
        auto it = cells_.find(k);
        if (it == cells_.end()) {continue;}
        const auto & c = it->second;
        if (c.owner == t.identity && eligible(c,t.profiles.at(k)) &&
            (!c.stable || (!has(seen,k) && stamp-c.upper_vacant <= capture_max_age))) {
          expiring_[k] = time+moving_timeout;
        }
      }
    }
    for (const auto & k : keys) {
      const auto & c = cells_.at(k);
      if (stamp < t.moving_until && !c.stable && eligible(c,t.profiles.at(k))) {
        expiring_[k] = stamp+moving_timeout;
      } else {
        expiring_.erase(k);
      }
    }
    t.center = center;
    t.seen = stamp;
    t.keys = keys;
    tracks.push_back(std::move(t));
  }
  tracks_.swap(tracks);
}

namespace {
using BridgeLevels = std::array<std::vector<double>,3>;

// At grazing incidence a whole bridge section can fall between sampled
// image rows. Project its full footprint onto this exposure's fitted floor.
// The plane locates pixels to check, never supplies a height observation.
bool supplement_bridge(const Capture & frame, const Config & cfg, const XYZ & plane,
  const XYZ & lip, const XY & dir, double slope, size_t & budget, BridgeLevels & levels)
{
  const auto & k = frame.intrinsics;
  const auto & image = frame.image;
  const Pose eye = frame.eye();
  const XYZ normal = frame.base.rotation*XYZ(-plane.x(),-plane.y(),1.);
  const double offset = plane.z()-frame.camera.translation.z();
  if (!image.data || !k.valid() || !(normal.z() > 0.) || !(offset < 0.)) {return false;}
  const XY side(-dir.y(),dir.x());
  int left = image.width, right = -1, top = image.height, bottom = -1;
  // A projected lip can be displaced from the last direct floor sample.
  // Inspect an extra polar bin on either side for contradictions only.
  const double start = -.5*cfg.voxel-lip_range_bin;
  const double end = 2.5*cfg.voxel+lip_range_bin;
  for (double along : {start,end}) {
    for (double across : {-.65,.65}) {
      const XY xy = lip.head<2>()+along*dir+cfg.voxel*across*side;
      const double z = eye.translation.z()+
        (offset-normal.head<2>().dot(xy-eye.translation.head<2>()))/normal.z();
      const XYZ p = eye.local(XYZ(xy.x(),xy.y(),z));
      if (!(p.z() >= cfg.min_range && p.z() <= cfg.max_range)) {return false;}
      const double u = k.fx*p.x()/p.z()+k.cx, v = k.fy*p.y()/p.z()+k.cy;
      if (!(u >= 0 && u <= image.width-1 && v >= 0 && v <= image.height-1)) {return false;}
      left = std::min(left,int(u));
      right = std::max(right,int(std::ceil(u)));
      top = std::min(top,int(v));
      bottom = std::max(bottom,int(std::ceil(v)));
    }
  }
  const size_t pixels = size_t(right-left+1)*(bottom-top+1);
  if (pixels > budget) {return false;}
  budget -= pixels;
  BridgeLevels extra;
  for (int v = top; v <= bottom; ++v) {
    for (int u = left; u <= right; ++u) {
      const XYZ ray = eye.rotation*XYZ((u-k.cx)/k.fx,(v-k.cy)/k.fy,1.);
      const double incidence = normal.dot(ray);
      if (!(incidence < 0.)) {continue;}
      const XYZ target = eye.translation+ray*(offset/incidence)-lip;
      const double along = target.head<2>().dot(dir);
      if (along < start || along >= end ||
        std::abs(target.head<2>().dot(side)) > .65*cfg.voxel) {continue;}
      // Inspect even the unsampled columns for holes, foreground objects
      // and wheel shadows. A missing or contradictory ray cannot fill a gap.
      const double depth = image.raw(u,v)*image.scale;
      if (!(depth >= cfg.min_range && depth <= cfg.max_range && depth*ray.norm() <= cfg.max_range) ||
        frame.occluded(u,v,depth) || std::abs(depth*incidence-offset) > cfg.floor_band) {return false;}
      // At a shallow angle the far face of a slot can be centimetres
      // behind the expected return but only millimetres below the plane.
      const double expected = offset/incidence;
      if (std::abs(depth-expected) > cfg.noise_k*cfg.noise_coeff*expected*expected) {return false;}
      if (along < -.5*cfg.voxel || along >= 2.5*cfg.voxel) {continue;}
      const XYZ delta = ray*depth;
      if (delta.head<2>().norm() > cfg.floor_clear_range) {return false;}
      const XYZ measured = eye.translation+delta-lip;
      const double x = measured.head<2>().dot(dir);
      if (std::abs(measured.z()) > 2*cfg.floor_band+slope*std::abs(x)) {return false;}
      if (u%cfg.decimation || !(v%cfg.decimation) || x < -.5*cfg.voxel || x >= 2.5*cfg.voxel ||
        std::abs(measured.head<2>().dot(side)) > .65*cfg.voxel) {continue;}
      const int bin = std::clamp<int>(floor_index(x/cfg.voxel+.5),0,2);
      if (levels[bin].size() < 3) {extra[bin].push_back(measured.z());}
    }
  }
  for (size_t i = 0; i < levels.size(); ++i) {
    if (levels[i].size()+extra[i].size() < 3) {return false;}
  }
  for (size_t i = 0; i < levels.size(); ++i) {
    levels[i].insert(levels[i].end(),extra[i].begin(),extra[i].end());
  }
  return true;
}
}  // namespace

Keys RetainedObjects::bridged_drops(const Capture & frame, const Evidence & e, const Keys & observed)
{
  if (drops_.empty()) {return {};}
  const double span = 4*cfg_.voxel, slope = std::tan(radians(cfg_.grade_limit_deg));
  const double tolerance = 2*cfg_.floor_band;
  std::map<Key,Points> groups;
  for (const auto & point : e.floor) {
    const XYZ world = frame.base.world(point);
    groups[cell(world.head<2>(),span)].push_back(world);
  }
  const auto veto = [&](const XY & xy) {
    XYZ world = frame.base.world(XYZ(xy.x(),xy.y(),-cfg_.base_height));
    world.z() = NAN;
    groups[cell(world.head<2>(),span)].push_back(world);
  };
  if (!e.floor.empty()) {
    for (const auto & point : e.elevated) {veto(point.head<2>());}
    for (const auto & xy : e.crossings) {veto(xy);}
  }
  // Bound additional work across all retained lips to one sampled image.
  size_t budget = e.sampled;
  Keys witnessed;
  for (const auto & [key,lip] : drops_) {
    if (!lip.direction || has(observed,key)) {continue;}
    const auto reject = [&](const char * reason,int bin,size_t support,double delta=NAN,double limit=NAN) {
      trace.rejected[trace.rejection_count++ % MemoryTrace::capacity] =
        {reason,key,frame.source_ns,lip.point,bin,support,delta,limit};
    };
    if (e.floor.empty()) {reject("no_floor",-1,0); continue;}
    const auto tile = cell(lip.point.head<2>(),span);
    const auto dir = *lip.direction;
    BridgeLevels levels;
    bool supported = true;
    for (int dx = -1; dx <= 1 && supported; ++dx) {
      for (int dy = -1; dy <= 1 && supported; ++dy) {
        const auto it = groups.find({tile[0]+dx,tile[1]+dy});
        if (it == groups.end()) {continue;}
        for (const auto & p : it->second) {
          const XYZ sample = p-lip.point;
          const double along = sample.head<2>().dot(dir);
          const double lateral = sample.y()*dir.x()-sample.x()*dir.y();
          if (std::abs(lateral) > .65*cfg_.voxel || along < -.5*cfg_.voxel || along >= 2.5*cfg_.voxel) {
            continue;
          }
          const double limit = tolerance+slope*std::abs(along);
          const int bin = std::isfinite(along) ? std::clamp<int>(floor_index(along/cfg_.voxel+.5),0,2) : -1;
          if (bin < 0) {reject("veto",bin,0); supported = false; break;}
          if (!(std::abs(sample.z()) <= limit)) {
            if (std::isfinite(sample.z())) {reject("height",bin,levels[bin].size(),sample.z(),limit);}
            else {reject("veto",bin,levels[bin].size());}
            supported = false;
            break;
          }
          levels[bin].push_back(sample.z());
        }
      }
    }
    if (supported && cfg_.decimation > 1 && e.reference.fitted && budget &&
      std::any_of(levels.begin(),levels.end(),[](const auto & l) {return l.size() < 3;}) &&
      std::any_of(levels.begin(),levels.end(),[](const auto & l) {return !l.empty();})) {
      supplement_bridge(frame,cfg_,*e.reference.fitted,lip.point,dir,slope,budget,levels);
    }
    double previous = NAN;
    const double band = tolerance+slope*cfg_.voxel;
    for (int bin = 0; supported && bin < 3; ++bin) {
      auto & level = levels[bin];
      if (level.size() < 3) {reject("samples",bin,level.size()); supported = false; break;}
      std::sort(level.begin(),level.end());
      const double median = .5*(level[(level.size()-1)/2]+level[level.size()/2]);
      const double spread = level.back()-level.front();
      if (spread > band || std::abs(median-previous) > band) {
        if (spread > band) {reject("spread",bin,level.size(),spread,band);}
        else {reject("step",bin,level.size(),median-previous,band);}
        supported = false;
        break;
      }
      previous = median;
    }
    if (supported) {witnessed.insert(key);}
  }
  return witnessed;
}

void MemoryTrace::record_origin(const Capture & frame, const Evidence & e, const Key & key,
  const XYZ & local, const XYZ & world, int stride)
{
  const auto found = e.lip_sources.find({local.x(),local.y()});
  const auto & image = frame.image;
  if (found == e.lip_sources.end() || !image.data || image.width <= 0 || image.height <= 0 ||
    stride <= 0) {return;}
  const auto & source = found->second;
  if (source.point >= e.pixels.size() || source.point >= e.points.size()) {return;}
  const size_t pixel = e.pixels[source.point];
  const size_t cols = 1+(image.width-1)/stride;
  if (pixel/cols > size_t((image.height-1)/stride)) {return;}
  const int u = int(pixel%cols)*stride, v = int(pixel/cols)*stride;
  const double depth = image.raw(u,v)*image.scale;
  if (!std::isfinite(depth) || depth <= 0.) {return;}
  origins[origin_count++ % capacity] = {sequence,key,frame.source_ns,source.projected,u,v,depth,
    e.points[source.point],local,world,frame.camera.translation,e.reference.plane,e.reference.fitted};
}

void RetainedObjects::update(const Capture & frame, const Evidence & e, const Points & witnesses,
  const Locations & marks, const Points & lips)
{
  const double stamp = frame.stamp;
  if (stamp <= last_stamp_) {return;}
  const auto & f = frame;
  const auto & cfg = cfg_;
  const double previous_stamp = last_stamp_;
  const bool consecutive = stamp-previous_stamp <= capture_max_age;
  last_stamp_ = stamp;
  const Exposure view{frame,frame.eye(),e.reference.fitted};
  record_pose(stamp,frame.base);
  const XY base = frame.base.translation.head<2>();
  const auto & intr = frame.intrinsics;
  double blind_range = 0.;
  for (auto u : {0,frame.image.width-1}) {
    for (auto v : {0,frame.image.height-1}) {
      const XYZ ray((u-intr.cx)/intr.fx,(v-intr.cy)/intr.fy,1.);
      blind_range = std::max(blind_range,frame.camera.world(cfg.min_range*ray).head<2>().norm());
    }
  }
  vacancy_radius_ = blind_range+cfg.floor_check_length+std::sqrt(2.)*cfg.voxel;
  current_ = observe(frame,e,witnesses,marks);
  const auto prior_ns = last_frame_ns_;
  last_frame_ns_ = frame.source_ns;
  native_support_ = current_;
  const auto conflict = [&](const XYZ & p) {
    const auto k = cell(f.base.world(p).head<2>(),cfg.voxel);
    auto it = cells_.find(k);
    if (it == cells_.end()) {return;}
    auto & c = it->second;
    scan_votes_.erase(k);
    c.votes = 0;
    c.last_vote = c.upper_vacant = -infinity;
    // Unconfirmed evidence may be a low remnant underneath the old height.
    // Latch the need for measured floor until this occupancy is withdrawn.
    if (!has(current_,k) && !c.floor_required) {
      c.floor_required = true;
      trace_cell(MemoryTrace::reviews,"floor_required",k,c,frame.source_ns);
    }
    native_support_.insert(k);
    // Raw support vetoes clearing but cannot renew a confirmed registration.
  };
  for (const auto & k : current_) {scan_votes_.erase(k);}
  for (const auto & p : e.obstacles) {conflict(p);}
  for (const auto & p : e.elevated) {conflict(p);}
  for (const auto & p : e.faces) {conflict(p);}
  for (const auto & p : e.lips) {conflict(p);}
  for (const auto & p : e.points) {
    if (residual(p,f.camera.translation,e.reference.plane) > cfg.floor_support_band()) {conflict(p);}
  }
  for (const auto & k : current_) {
    auto & c = cells_.at(k);
    if (c.prior_view) {continue;}
    bool arrived = false, hidden = false;
    for (const auto & past : history_) {
      if (stamp-past.capture.stamp > .5) {continue;}
      const auto high = visibility(c.witnesses[1],past,false);
      arrived |= high.past;
      hidden |= high.foreground || visibility(c.witnesses[0],past,false).foreground;
    }
    c.prior_view = arrived ? 1 : hidden ? -1 : 0;
  }
  Keys vacated, upper, occupied;
  bool occupied_indexed = false;
  for (const auto & k : nearby(view.eye.translation.head<2>(),cfg.max_range)) {
    if (has(current_,k)) {continue;}
    auto & c = cells_.at(k);
    const bool partial = single_view_.count(k);
    const bool hi = visibility(c.witnesses[1],view,partial).past;
    if (hi) {
      if (consecutive && c.upper_vacant == previous_stamp &&
          c.witnesses[1].z()-c.witnesses[0].z() > cfg.voxel) {upper.insert(k);}
      c.upper_vacant = stamp;
    }
    bool floor_clear = false;
    const XYZ & plane = e.reference.plane;
    const auto why = !e.reference.observed ? FloorView::unobserved_plane :
      has(native_support_,k) ? FloorView::native_support : drops_.count(k) ? FloorView::drop :
      (std::abs(stamp-scan_stamp_) < capture_max_age && has(lidar_,k)) ? FloorView::lidar_support :
      floor_vacant(c,view,plane,hi);
    if (why == FloorView::clear) {
      if (!occupied_indexed) {
        for (const auto & p : e.points) {
          if (residual(p,f.camera.translation,plane) > cfg.floor_support_band()) {
            occupied.insert(cell(f.base.world(p).head<2>(),cfg.voxel));
          }
        }
        for (const auto & p : e.lips) {occupied.insert(cell(f.base.world(p).head<2>(),cfg.voxel));}
        occupied_indexed = true;
      }
      floor_clear = !has(occupied,k);
    }
    const bool prior_vote = consecutive && c.last_vote == previous_stamp;
    c.votes = floor_clear ? (prior_vote ? c.votes : 0)+1 : 0;
    c.last_vote = stamp;
    if (c.votes >= 2) {
      trace_cell(MemoryTrace::withdrawals,"floor_clear",k,c,frame.source_ns,prior_ns);
      vacated.insert(k);
      recently_vacated_[k] = stamp+moving_timeout;
      remove(k);
    } else if (floor_clear || why != c.last_review || why == FloorView::clear) {
      static constexpr const char * reasons[] = {"floor_vote","range","upper_blocked","outside_image",
        "occluded","missing_returns","raised_return","insufficient_floor","unobserved_plane",
        "native_support","lidar_support","drop"};
      static_assert(std::size(reasons) == size_t(FloorView::drop)+1);
      const char * reason = !floor_clear && why == FloorView::clear ? "occupied" : reasons[size_t(why)];
      trace_cell(MemoryTrace::reviews,reason,k,c,frame.source_ns,
        why == FloorView::lidar_support ? last_scan_ns_ : 0);
      c.last_review = why;
    }
  }
  motion(stamp,current_,vacated,upper);
  history_.push_back(view);
  if (history_.size() > 4) {history_.pop_front();}
  current_drops_.clear();
  for (const auto & p : lips) {
    const XYZ world = f.base.world(p);
    const Key key = cell(world.head<2>(),cfg.voxel);
    const auto reference = anchor((world.head<2>()-base).norm());
    auto [it, fresh] = drops_.try_emplace(key,Lip{world,{},reference});
    dirty |= fresh;
    auto & lip = it->second;
    lip.anchor = reference;
    if (!lip.direction) {
      const XY ray = world.head<2>()-view.eye.translation.head<2>();
      if (ray.norm() > cfg.voxel) {
        lip.point = world;
        lip.direction = ray.normalized();
      }
    }
    current_drops_.insert(key);
    if (fresh) {
      trace_lip("lip_mark",key,lip,frame.source_ns);
      trace.record_origin(frame,e,key,p,lip.point,cfg.decimation);
    }
    drop_holds_.erase(key);
  }
  auto bridged = bridged_drops(frame,e,current_drops_);
  const auto removals = consecutive ? intersection(bridged,floor_votes_) : Keys{};
  for (const auto & k : floor_votes_) {
    if (!has(removals,k)) {
      trace_lip(consecutive ? "bridge_broken" : "bridge_gap",k,drops_.at(k),frame.source_ns,prior_ns);
    }
  }
  for (const auto & k : bridged) {
    if (!has(removals,k)) {trace_lip("bridge_vote",k,drops_.at(k),frame.source_ns);}
  }
  for (const auto & k : removals) {
    trace_lip("bridge_clear",k,drops_.at(k),frame.source_ns,prior_ns);
    drops_.erase(k);
    drop_holds_.erase(k);
    bridged.erase(k);
  }
  if (!removals.empty()) {dirty = withdrawn = true;}
  floor_votes_.swap(bridged);
  expire_registration(stamp);
  expire(stamp);
}

GuardClouds RetainedObjects::clouds(bool current, const Pose & pose) const
{
  const XY translation = pose.translation.head<2>();
  const double yaw = std::atan2(pose.rotation(1,0),pose.rotation(0,0));
  Keys keys = nearby(translation,horizon);
  if (current) {keys.insert(current_.begin(),current_.end());}
  std::map<Key,XY> brake, measured;
  for (const auto & key : keys) {
    const auto it = cells_.find(key);
    if (it == cells_.end()) {continue;}
    const auto & c = it->second;
    if (!c.registered) {continue;}
    // Preserve the measured height when changing frames: base_link contains
    // the estimator's roll/pitch as well as yaw, on both faces.
    const XYZ local_low = pose.local(c.witnesses[0]), local_high = pose.local(c.witnesses[1]);
    const XY local = local_low.head<2>().squaredNorm() <= local_high.head<2>().squaredNorm() ?
      XY(local_low.head<2>()) : XY(local_high.head<2>());
    const XY low = c.witnesses[0].head<2>()-translation, high = c.witnesses[1].head<2>()-translation;
    const XY p = low.squaredNorm() <= high.squaredNorm() ? low : high;
    const double r = p.norm();
    if (r > horizon && !(current && c.seen == last_stamp_)) {continue;}
    const XY direction = p/std::max(r,1.e-9);
    double extent = .5*cfg_.voxel*direction.cwiseAbs().sum();
    const double face = std::max(0.,std::min(r,(centre(key,cfg_.voxel)-translation).dot(direction))-extent);
    brake.emplace(key,r <= horizon ? XY(face*direction) : p);
    if (current && has(current_,key) && c.seen == last_stamp_) {
      measured.emplace(key,Eigen::Rotation2Dd(yaw)*local);
    }
  }
  const auto closer = [](auto & cloud, const Key & k, const XY & p) {
    auto [it,fresh] = cloud.try_emplace(k,p);
    if (!fresh && p.squaredNorm() < it->second.squaredNorm()) {it->second = p;}
  };
  for (const auto & [key,lip] : drops_) {
    XY delta = centre(key,cfg_.voxel)-translation;
    if (delta.squaredNorm() > horizon*horizon && !(current && has(current_drops_,key))) {continue;}
    if (lip.direction) {
      const XY point = lip.point.head<2>()-translation;
      const XY inset = point-.5*lip_range_bin*(*lip.direction);
      delta = inset.squaredNorm() < point.squaredNorm() ? inset : point;
      if (current && has(current_drops_,key)) {closer(measured,key,point);}
    }
    closer(brake,key,delta);
  }
  const auto cloud = [&](const auto & points) {
    KeyedCloud result;
    for (const auto & [key,point] : points) {
      result.keys.push_back(key);
      result.points.push_back(toward_base(point,yaw));
    }
    return result;
  };
  return {cloud(brake),cloud(measured)};
}

Locations RetainedObjects::snapshot() const
{
  Keys keys;
  for (const auto & [key,c] : cells_) {keys.insert(key);}
  for (const auto & item : drops_) {keys.insert(item.first);}
  Locations result;
  for (const auto & k : keys) {
    result.push_back(((Eigen::Vector2f(k[0],k[1]).array()+.5f)*float(cfg_.voxel)).matrix().cast<double>());
  }
  return result;
}

Locations RetainedObjects::drop_snapshot() const
{
  Locations result;
  for (const auto & [k,lip] : drops_) {
    result.push_back(lip.direction ? XY(lip.point.head<2>()-.5*lip_range_bin*(*lip.direction)) :
      centre(k,cfg_.voxel));
  }
  return result;
}

Keys RetainedObjects::transient_keys(double stamp) const
{
  Keys result;
  for (const auto * deadlines : {&expiring_,&recently_vacated_}) {
    for (const auto & [k,time] : *deadlines) {
      if (stamp < time) {result.insert(k);}
    }
  }
  return result;
}

Keys RetainedObjects::candidates(const std::vector<Key> & keys, double stamp) const
{
  Keys result;
  (void)keys;
  for (const auto & k : nearby(pose_xy_,horizon)) {
    if (!drops_.count(k) && !has(current_,k) &&
        !(std::abs(stamp-scan_stamp_) < capture_max_age && has(lidar_,k))) {result.insert(k);}
  }
  return result;
}

Keys RetainedObjects::exclusions(double now, const Keys & candidates, const std::map<Key,double> & since) const
{
  // A reobservation request cannot suppress a blind low hazard merely because
  // LiDAR has no endpoint there. Verified vacancy removes it for all consumers.
  (void)now; (void)candidates; (void)since;
  return {};
}

void ReobservationLease::request(double stamp, const Keys & keys)
{
  if (stamp < stamp_) {return;}
  std::map<Key,double> next;
  for (const auto & k : keys) {
    const auto it = since_.find(k);
    next[k] = stamp-stamp_ < reobserve_duration && it != since_.end() ? it->second : stamp;
  }
  since_.swap(next);
  stamp_ = stamp;
}

Keys ReobservationLease::exclusions(double now, const RetainedObjects & memory, const Keys & candidates) const
{
  if (!(now-stamp_ >= 0 && now-stamp_ < reobserve_duration)) {return {};}
  return memory.exclusions(now,candidates,since_);
}

}  // namespace rover_autonomy::depth

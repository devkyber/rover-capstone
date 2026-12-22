#include "depth_geometry.hpp"

#include <map>

namespace rover_autonomy::depth {
namespace {
struct Polar {
  int az, bin;
  double radius;
};

struct RangeCell {
  int upper = 0, shallow = 0, middle = 0, deep = 0, span = 0, behind = 0, crossed = 0, very_deep = 0;
  double low = infinity, high = -infinity, farthest = -infinity;
  int sample = -1;
  bool face = false, deep_face = false, lower = false, normal_break = false, deep_break = false,
    shoulder = false, projected = false;
};
}  // namespace

void drop_geometry(Evidence & e, const XYZ & origin, const Config & cfg, double row_angle)
{
  if (!cfg.mark_drops || e.floor.empty() || e.crossings.empty()) {
    return;
  }
  const int na = std::ceil(360 / cfg.clear_bin_deg), nr = std::ceil(cfg.max_range/lip_range_bin)+1;
  const int end = std::min(nr-5, static_cast<int>(std::ceil(cfg.floor_clear_range/lip_range_bin)));
  if (end <= 2) {
    return;
  }
  std::vector<RangeCell> grid(na*nr);
  const auto at = [&](int az, int bin) -> RangeCell & {return grid[((az+na)%na)*nr+bin];};
  const auto polar = [&](const XY & p, bool f32) -> Polar {
    XY d = p-origin.head<2>();
    if (f32) {
      d = (p.cast<float>()-origin.head<2>().cast<float>()).cast<double>();
    }
    const double angle = f32 ? double((std::atan2(float(d.y()),float(d.x()))+float(pi))*float(na/(2*pi))) :
      (std::atan2(d.y(),d.x())+pi)*(na/(2*pi));
    const double r = f32 ? double(std::hypot(float(d.x()), float(d.y()))) : d.norm();
    const double bin = f32 ? double(float(r)/float(lip_range_bin)) : r/lip_range_bin;
    return {int(angle)%na, std::min(int(bin),nr-1), r};
  };
  for (size_t i = 0; i < e.floor.size(); ++i) {
    auto p = polar(e.floor[i].head<2>(), true);
    auto & c = at(p.az, p.bin);
    ++c.upper;
    if (p.radius >= c.farthest) {
      c.farthest = p.radius;
      c.sample = i;
    }
  }
  std::vector<Polar> crossed, measured;
  crossed.reserve(e.crossings.size());
  measured.reserve(e.crossings.size());
  int deep_samples = 0;
  for (size_t i = 0; i < e.crossings.size(); ++i) {
    const auto p = polar(e.crossings[i], false), q = polar(e.lower[i], true);
    crossed.push_back(p);
    measured.push_back(q);
    const double d = e.depressions[i];
    auto & c = at(p.az, q.bin);
    auto & ray = at(p.az, p.bin);
    c.low = std::min(c.low, d);
    c.high = std::max(c.high, d);
    ray.behind += d >= .45*cfg.drop_min;
    if (d >= cfg.drop_min) {
      ++deep_samples;
      ++c.deep;
      ++ray.crossed;
      if (d >= 2*cfg.drop_min) {++c.span; ++ray.very_deep;}
    } else if (d >= .5*cfg.drop_min) {
      ++c.middle;
    } else {
      ++c.shallow;
    }
  }
  if (deep_samples >= 6) {
    const double band = std::max(4*cfg.floor_band, .25*cfg.drop_min);
    const double height = origin.z()-e.reference.plane.z();
    std::vector<std::pair<double,double>> levels(na*nr, {infinity,-infinity});
    for (size_t i = 0; i < crossed.size(); ++i) {
      if (e.depressions[i] >= cfg.drop_min) {
        auto & level = levels[crossed[i].az*nr+measured[i].bin];
        level.first = std::min(level.first, e.depressions[i]);
        level.second = std::max(level.second, e.depressions[i]);
      }
    }
    for (double offset : {0., band/2}) {
      std::map<int64_t, int> votes;
      for (size_t i = 0; i < crossed.size(); ++i) {
        const int az = crossed[i].az, rad = measured[i].bin;
        const auto [low, high] = levels[az*nr+rad];
        if (e.depressions[i] >= cfg.drop_min && high-low < 2*band) {
          const auto level = floor_index((e.depressions[i]+offset)/band);
          ++votes[(level*na+az)*nr+rad];
          ++votes[(level*na+(az+na-1)%na)*nr+rad];
        }
      }
      std::vector<int64_t> occupied;
      for (const auto & [key, count] : votes) {
        if (count >= 2) {occupied.push_back(key);}
      }
      for (size_t i = 1; i+1 < occupied.size(); ++i) {
        const auto key = occupied[i];
        const int bin = key%nr, bearing = (key/nr)%na;
        const double r = (bin+.5)*lip_range_bin;
        const double h = std::max(height+(key/nr/na+.5)*band-offset, cfg.drop_min);
        const double spacing = std::max(2.,std::ceil(1.5*row_angle*(r*r+h*h)/(h*lip_range_bin)));
        if (key-occupied[i-1] <= spacing && occupied[i+1]-key <= spacing &&
            occupied[i-1]/nr == occupied[i+1]/nr) {
          at(bearing,bin).lower = at(bearing+1,bin).lower = true;
        }
      }
    }
  }
  for (int az = 0; az < na; ++az) {
    bool face = false, deep_face = false;
    for (int j = nr-2; j >= 0; --j) {
      auto & c = at(az,j);
      const auto & next = at(az,j+1);
      const bool column = c.shallow+next.shallow >= 2 && c.middle+next.middle >= 2 &&
        c.deep+next.deep >= 2;
      face |= column;
      deep_face |= column && c.span+next.span >= 2;
      c.face = face;
      c.deep_face = deep_face;
      c.projected = e.reference.fitted && c.very_deep >= 4 && next.very_deep >= 4 &&
        deep_face && !c.upper && j*lip_range_bin < cfg.floor_clear_range;
    }
  }
  std::vector<bool> has_lower(na*nr);
  for (int az = 0; az < na; ++az) {
    bool lower = false;
    for (int j = nr-1; j >= 0; --j) {
      lower |= at(az,j).lower || at(az-1,j).lower || at(az+1,j).lower;
      has_lower[az*nr+j] = lower;
    }
  }
  for (int az = 0; az < na; ++az) {
    for (int j = 2; j < end; ++j) {
      auto & c = at(az,j);
      const auto & l2 = at(az,j-2), & l1 = at(az,j-1);
      const auto & r1 = at(az,j+1), & r2 = at(az,j+2);
      const bool upper = l2.upper >= 2 && l1.upper >= 2 && !l2.behind && !l1.behind && !r1.upper && !r2.upper;
      const bool deep = c.crossed+r1.crossed+r2.crossed >= 3;
      c.normal_break = upper && r1.behind >= 2 && r2.behind >= 2 && deep && r1.face;
      c.deep_break = upper && c.behind+r1.behind+r2.behind >= 4 && deep && r1.deep_face;
      const auto empty = [](const RangeCell & r) {return r.upper+r.shallow+r.middle+r.deep == 0;};
      c.shoulder = upper && r1.shallow >= 2 && r1.high < .6*cfg.drop_min &&
        r2.shallow+r2.middle >= 2 && r2.high < cfg.drop_min && r2.low > r1.high+cfg.floor_band &&
        empty(at(az,j+3)) && empty(at(az,j+4));
    }
  }
  const auto caution = [&](int az, int j) {
    const auto & c = at(az,j);
    return (c.normal_break && !has_lower[((az+na)%na)*nr+j+1]) || c.shoulder;
  };
  const auto normal = [&](int az, int j) {return at(az,j).normal_break;};
  const auto deep = [&](int az, int j) {return at(az,j).deep_break;};
  const auto projected = [&](int az, int j) {return at(az,j).projected;};
  const auto adjacent = [&](const auto & mask, int az, int j, int low, int high) {
    return mask(az,j) || (j > low && mask(az,j-1)) || (j+1 < high && mask(az,j+1));
  };
  std::set<int> lips, crests;
  std::vector<int> first(na,nr);
  for (int az = 0; az < na; ++az) {
    for (int j = 2; j < end; ++j) {
      const auto joint = [&](const auto & mask, bool both) {
        const bool left = adjacent(mask,az-1,j,2,end), right = adjacent(mask,az+1,j,2,end);
        return mask(az,j) && (both ? left && right : left || right);
      };
      const int sample = at(az,j).sample >= 0 ? at(az,j).sample : at(az,j-1).sample;
      if ((joint(normal,false) && has_lower[az*nr+j+1]) || joint(deep,true)) {
        lips.insert(sample);
      } else if (joint(caution,false)) {
        crests.insert(sample);
      }
    }
    for (int j = 0; j < nr-1; ++j) {
      if (projected(az,j) && adjacent(projected,az-1,j,0,nr-1) && adjacent(projected,az+1,j,0,nr-1)) {
        first[az] = j;
        break;
      }
    }
  }
  // Match the last occurrence of an XY pair, as in Pipeline::update's
  // height lookup. Synthetic geometry without a native ray has no source.
  const auto source = [&](size_t i, bool projected) {
    const auto & indices = projected ? e.lower_samples : e.floor_samples;
    const auto & p = e.lips.back();
    if (i < indices.size()) {e.lip_sources[{p.x(),p.y()}] = {indices[i],projected};}
  };
  for (auto i : lips) {
    e.lips.push_back(e.floor[i]);
    source(i,false);
  }
  for (auto i : crests) {e.crests.push_back(e.floor[i].head<2>());}
  if (e.reference.fitted) {
    std::vector<int> nearest(na,-1);
    for (size_t i = 0; i < crossed.size(); ++i) {
      const auto & p = crossed[i];
      auto & selected = nearest[p.az];
      if (e.depressions[i] >= 2*cfg.drop_min && p.bin == first[p.az] &&
          (selected < 0 || p.radius < crossed[selected].radius)) {
        selected = i;
      }
    }
    const auto & plane = *e.reference.fitted;
    for (int i : nearest) {
      if (i >= 0) {
        const auto & p = e.crossings[i];
        e.lips.emplace_back(p.x(), p.y(), plane.z()+(p-origin.head<2>()).dot(plane.head<2>()));
        source(i,true);
      }
    }
  }
}

}  // namespace rover_autonomy::depth

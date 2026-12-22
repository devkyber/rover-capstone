#pragma once

#include "depth_memory.hpp"

#include <nlohmann/json.hpp>

namespace rover_autonomy::depth {

// Called only by the 1 Hz status writer. Header stamps stay integer nanoseconds;
// prior_ns is the preceding supporting or interrupted sample, zero if absent.
inline nlohmann::json memory_report(const MemoryTrace & trace, double voxel)
{
  using Json = nlohmann::json;
  Json result = {{"sequence",trace.sequence},{"voxel_m",voxel}};
  constexpr const char * names[] = {"marks","reviews","withdrawals","lips"};
  static_assert(std::size(names) == MemoryTrace::groups);
  const auto mm = [](const XYZ & p) {
    return std::array<int64_t,3>{std::llround(p.x()*1000),std::llround(p.y()*1000),std::llround(p.z()*1000)};
  };
  for (size_t group = 0; group < MemoryTrace::groups; ++group) {
    const size_t count = trace.counts[group];
    if (!count) {continue;}
    auto & bucket = result[names[group]];
    bucket["count"] = count;
    auto & events = bucket["samples"];
    for (size_t i = count-std::min(count,MemoryTrace::capacity); i < count; ++i) {
      const auto & e = trace.samples[group][i%MemoryTrace::capacity];
      Json row = {{"seq",e.sequence},{"action",e.action},{"cell",e.key},{"source_ns",e.source_ns}};
      if (e.prior_ns) {row["prior_ns"] = e.prior_ns;}
      if (group == MemoryTrace::lips) {
        row["lip_mm"] = mm(e.low);
        row["direction_xy"] = {e.high.x(),e.high.y()};
      } else {
        row["low_mm"] = mm(e.low);
        row["high_mm"] = mm(e.high);
        row["floor_required"] = e.floor_required;
      }
      events.push_back(std::move(row));
    }
  }
  // Plane entries are dz/dx, dz/dy and base-frame z (metres) at the
  // camera XY. The measured return can lie well beyond a projected lip.
  if (const size_t n = trace.origin_count) {
    auto & bucket = result["lip_origins"];
    bucket["count"] = n;
    for (size_t i = n-std::min(n,MemoryTrace::capacity); i < n; ++i) {
      const auto & r = trace.origins[i%MemoryTrace::capacity];
      Json row = {{"seq",r.sequence},{"cell",r.key},{"source_ns",r.source_ns},
        {"projected",r.projected},{"uv",{r.u,r.v}},{"depth_mm",std::llround(r.depth*1000)},
        {"return_base_mm",mm(r.measured)},{"lip_base_mm",mm(r.local)},{"lip_mm",mm(r.world)},
        {"eye_base_mm",mm(r.eye)},{"plane",{r.plane.x(),r.plane.y(),r.plane.z()}}};
      if (r.fitted) {row["fitted_plane"] = {r.fitted->x(),r.fitted->y(),r.fitted->z()};}
      bucket["samples"].push_back(std::move(row));
    }
  }
  const size_t count = trace.rejection_count;
  if (count) {
    auto & bucket = result["bridge_rejections"];
    bucket["count"] = count;
    for (size_t i = count-std::min(count,MemoryTrace::capacity); i < count; ++i) {
      const auto & r = trace.rejected[i%MemoryTrace::capacity];
      Json row = {{"reason",r.reason},{"cell",r.key},{"source_ns",r.source_ns},{"lip_mm",mm(r.lip)}};
      if (r.bin >= 0) {
        row["bin"] = r.bin;
        row["samples_seen"] = r.support;
      }
      if (std::isfinite(r.delta)) {
        row["delta_mm"] = std::llround(r.delta*1000);
        row["limit_mm"] = std::llround(r.limit*1000);
      }
      bucket["samples"].push_back(std::move(row));
    }
  }
  return result;
}

}  // namespace rover_autonomy::depth

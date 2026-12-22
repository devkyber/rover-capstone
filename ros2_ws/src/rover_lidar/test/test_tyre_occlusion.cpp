#include "wheel_returns.hpp"

#include <map>
#include <stdexcept>

using namespace rover_lidar;

// 20261216-144104_boot, 14:43:12. Raw left-front tread, not scan_external.
Turn field_turn()
{
  Turn t;
  t.ranges.assign(1800, INFINITY);
  t.intensities.assign(1800, 0.f);
  size_t i = 266;
  for (int mm : {282,280,279,279,277,276,279,283,286,289,295,314,320,325,330,336,
      338,343,347,347,333,318,295,283,276,268,266,266,265,265,264,264}) {
    t.ranges[i] = mm*.001;
    t.intensities[i++] = 245.f;
  }
  return t;
}

std::vector<size_t> classify(const Turn & t, double a, double b, double stamp,
  bool mirrored = false, double y = .121)
{
  const auto sign = mirrored ? -1. : 1.;
  ScanAssembler scan(.2, 0., .05, 25., false);
  WheelReturns filter({{"wheel",.13975,sign*y,sign*.1025}}, .128, .048,
    {0.,0.,.0732}, {1.,0.,0.,0.}, scan, .1031, .0175, "calibrated_echo");
  filter.update(1., std::map<std::string,double>{{"wheel", sign*a}});
  filter.update(1.02, std::map<std::string,double>{{"wheel", sign*b}});
  std::vector<size_t> hits;
  auto masked = filter.mask(t, stamp, 0., nullptr, &hits);
  if (masked != filter.mask(t, stamp, 0.)) {throw std::runtime_error("diagnostics changed filter");}
  return hits;
}

int main()
{
  const double a = -.01534;
  const auto field = field_turn();
  const auto found = [](const auto & v, size_t i) {
    return std::find(v.begin(), v.end(), i) != v.end();
  };
  for (double at : {1.01, 1.024}) {
    auto hits = classify(field, a, a, at);
    for (size_t i = 282; i <= 286; ++i) {
      if (!found(hits,i)) {throw std::runtime_error("field lobe escaped");}
    }
  }
  auto mirror = field;
  std::reverse(mirror.ranges.begin()+1, mirror.ranges.end());
  std::reverse(mirror.intensities.begin()+1, mirror.intensities.end());
  if (!found(classify(mirror,a,a,1.01,true),1800-284)) {throw std::runtime_error("mirror");}
  if (!classify(field,a,a,1.09).empty() || !classify(field,a,NAN,1.01).empty() ||
    !classify(field,a,a+.04,1.01).empty() || !classify(field,a,a+.005,1.024).empty() ||
    !classify(field,a,a,1.01,false,.05).empty()) {throw std::runtime_error("stale or wrong geometry");}
  auto test = [&](const Turn & t, size_t i) {
    if (found(classify(t,a,a,1.01),i)) {throw std::runtime_error("unconfirmed hit removed");}
  };
  for (int width : {1, 3, 4, 7, 15}) {
    auto post = field;
    for (int i = 284-width/2; i < 284-width/2+width; ++i) {post.ranges[i] = .329;}
    test(post,284);
  }
  auto wall = field;
  for (int i=270; i<300; ++i) {wall.ranges[i] = .285/std::sin(i*circle_rad/1800);}
  test(wall,284);
  auto isolated = field;
  for (int i=260; i<310; ++i) {if (i != 284) {isolated.ranges[i] = INFINITY;}}
  test(isolated,284);
  auto weak = field;
  weak.intensities[284] = 0.f;
  test(weak,284);
  weak.intensities.clear();
  test(weak,284);
  // 14:56:49, right wheel turned outward. The surface beyond the
  // tread is real. Keep its plateau while suppressing the mixed ramp.
  auto corner = isolated;
  size_t bin = 1562;
  for (int mm : {263,264,264,265,265,266,269,271,275,285,298,308,337,350,409,
      427,440,442,444,444,443,443,444,443,444,444,442,442,443,441,440,438,
      436,433,427,392,376,364,320,307,286,281,279,277,275,273,273,273}) {
    corner.ranges[bin] = .001*mm;
    corner.intensities[bin++] = 250.f;
  }
  const double right = -39.9*circle_rad/360;
  const auto mixed = classify(corner,right,right,1.01,true);
  if (!found(mixed,1598)) {throw std::runtime_error("mixed return");}
  for (int i = 1578; i <= 1594; ++i) {
    if (found(mixed,i)) {throw std::runtime_error("background lost");}
  }
  for (int i = 1595; i <= 1600; ++i) {corner.ranges[i] = .387;}
  const auto obstacle = classify(corner,right,right,1.01,true);
  for (int i = 1595; i <= 1600; ++i) {
    if (found(obstacle,i)) {throw std::runtime_error("corner post lost");}
  }
}

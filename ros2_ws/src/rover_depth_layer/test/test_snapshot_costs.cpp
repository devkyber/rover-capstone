#include <stdexcept>
#include <set>
#include <utility>

#include "rover_depth_layer/snapshot_costs.hpp"

int main()
{
  using namespace rover_depth_layer;
  SnapshotCosts layer;
  Grid g{0, 0, 1, 8, 8};
  std::set<std::pair<double, double>> dirty;
  std::set<std::pair<int, int>> painted;
  auto touch = [&](double x, double y) {dirty.emplace(x, y);};
  auto paint = [&](int x, int y) {painted.emplace(x,y);};
  auto require = [](bool ok) {if (!ok) {throw std::logic_error("incorrect snapshot composition");}};

  layer.replace({{1.2,3.0,0},{1.4,3.2,0},{2.4,1.4,0}}, g, touch, false);
  require(dirty.size() == 2);
  dirty.clear();
  layer.replace({{2.4,1.4,0}}, g, touch, false);
  require(dirty.size() == 1 && dirty.count({1.5,3.5}));
  layer.paint(0,0,8,8,paint);
  require(painted.size() == 1 && painted.count({2,1}));
  dirty.clear();
  g.x = 1;
  layer.replace({{2.4,1.4,0}}, g, touch, false);
  painted.clear();
  layer.paint(0,0,8,8,paint);
  require(dirty.count({2.5,1.5}) && painted.count({1,1}));
  dirty.clear();
  layer.replace({}, g, touch, false);
  painted.clear();
  layer.paint(0,0,8,8,paint);
  require(dirty.count({2.5,1.5}) && painted.empty());

  // A drop just beyond the rolling edge still contributes its keep-out.
  dirty.clear();
  layer.replace({{0.75, 3.5, 0}}, g, touch, false, 1.0);
  layer.paint(0,0,8,8,paint);
  require(painted.size() == 3 && painted.count({0,3}) && !painted.count({1,3}));
  require(dirty.count({1.5,2.5}) && dirty.count({1.5,4.5}));
  dirty.clear();
  layer.replace({}, g, touch, false, 1.0);
  require(dirty.size() == painted.size());
  painted.clear();
  layer.paint(0,0,8,8,paint);
  require(painted.empty());
}

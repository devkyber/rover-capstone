// Exercise Nav2's dirty-window reset and layer recomposition contract on the
// producer's replayed snapshots. ROS TF/subscription delivery is tested separately.
#include "rover_depth_layer/snapshot_costs.hpp"
#include <fstream>
#include <iostream>
#include <limits>
#include <set>
#include <stdexcept>

using namespace rover_depth_layer;
using Cell = std::pair<int,int>;

class Composition
{
public:
  int frames = 0, withdrawn = 0, scan_checks = 0;
  void update(const Grid & grid, const std::vector<Point> & objects, const std::vector<Point> & scans)
  {
    const bool shifted = !core_.sameGrid(grid);
    if (shifted) {master_.assign(grid.width*grid.height,255);}
    std::set<Cell> dirty;
    auto index = [&](double x, double y) {
      return Cell{int(std::floor((x-grid.x)/grid.resolution)),int(std::floor((y-grid.y)/grid.resolution))};
    };
    auto valid = [&](Cell c) {return c.first >= 0 && c.second >= 0 &&
      c.first < int(grid.width) && c.second < int(grid.height);};
    core_.replace(objects,grid,[&](double x,double y) {
      const auto c = index(x,y); if (valid(c)) {dirty.insert(c);}
    },shifted);
    std::set<Cell> measured;
    for (auto p : scans) {const auto c = index(p.x,p.y); if (valid(c)) {measured.insert(c);}}
    if (!shifted) {dirty.insert(scan_cells_.begin(),scan_cells_.end());}
    dirty.insert(measured.begin(),measured.end());
    // The master resets dirty cells, then the independent scan layer repaints.
    for (auto c : dirty) {
      auto & cost = master_[c.second*grid.width+c.first];
      withdrawn += cost == 254;
      cost = 255;
    }
    for (auto c : measured) {master_[c.second*grid.width+c.first] = 254;}
    core_.paint(0,0,grid.width,grid.height,[&](int x,int y) {master_[y*grid.width+x] = 254;});
    auto expected = measured;
    for (auto p : objects) {const auto c = index(p.x,p.y); if (valid(c)) {expected.insert(c);}}
    for (unsigned y = 0; y < grid.height; ++y) {
      for (unsigned x = 0; x < grid.width; ++x) {
        if ((master_[y*grid.width+x] == 254) != bool(expected.count({x,y}))) {
          throw std::runtime_error("withdrawn snapshot mark survived recomposition");
        }
      }
    }
    for (auto c : measured) {
      if (master_[c.second*grid.width+c.first] != 254) {throw std::runtime_error("scan hit erased");}
      ++scan_checks;
    }
    scan_cells_ = std::move(measured);
    ++frames;
  }
private:
  SnapshotCosts core_;
  std::vector<unsigned char> master_;
  std::set<Cell> scan_cells_;
};

std::vector<Point> points(std::istream & in)
{
  size_t count; in >> count;
  std::vector<Point> result(count);
  for (auto & p : result) {in >> p.x >> p.y; p.z = 0.;}
  return result;
}

int main(int argc, char ** argv)
{
  try {
    if (argc != 2) {throw std::runtime_error("snapshot_replay fixture");}
    std::ifstream in(argv[1]);
    Composition local, global;
    double x,y;
    while (in >> x >> y) {
      const auto local_objects = points(in), local_scan = points(in);
      const auto global_objects = points(in), global_scan = points(in);
      if (!in) {throw std::runtime_error("truncated fixture");}
      local.update({x,y,.05,60,60},local_objects,local_scan);
      global.update({-5.,-5.,.05,240,240},global_objects,global_scan);
    }
    if (!local.frames) {throw std::runtime_error("empty replay");}
    std::cout << "frames=" << local.frames << " local_withdrawals=" << local.withdrawn <<
      " global_withdrawals=" << global.withdrawn << " preserved_scan_cells=" <<
      local.scan_checks+global.scan_checks << '\n';
  } catch (const std::exception & error) {std::cerr << error.what() << '\n'; return 1;}
}

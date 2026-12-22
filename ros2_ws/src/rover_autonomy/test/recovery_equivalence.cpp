#include <iomanip>
#include <iostream>
#include <string>

#include "recovery_people.hpp"
#include "recovery_terrain.hpp"
#include "recovery_view.hpp"

using namespace rover_autonomy::recovery;

Points points()
{
  size_t count;
  std::cin >> count;
  Points xy(count);
  for (auto & p : xy) {std::cin >> p.x >> p.y;}
  return xy;
}

Grid grid()
{
  Grid g;
  std::cin >> g.width >> g.height >> g.origin.x >> g.origin.y >> g.resolution;
  for (int i = 0; i < g.width * g.height; ++i) {
    int value;
    std::cin >> value;
    g.data.push_back(int8_t(value));
  }
  return g;
}

int main()
{
  {
    ForwardSource source;
    double x = 1.95e-18;
    ForwardSource::clean_yaw(x, -.54);
    if (x != 0.) {return 1;}
    x = .01;
    ForwardSource::clean_yaw(x, -.54);
    if (x != .01) {return 1;}
    Grid patch{2, 4, .1, {.66, -.2}, {0, 0, -1, 0, -1, 0, 0, 0}};
    if (ForwardSource::observed(patch, .1)) {return 1;}
    patch.data[2] = 0;
    if (!ForwardSource::observed(patch, .1)) {return 1;}
    if (!source.accept(1, .12, .35, true, true) || source.until != .35) {return 1;}
    if (!source.accept(2, .20, .45, false, true) || source.until != .45) {return 1;}
    if (!source.accept(3, .30, .55, false, false) || source.until != .45) {return 1;}
    if (!source.accept(4, .45, .65, false, true) || source.until > .45) {return 1;}
    if (!source.accept(5, .50, .75, true, true) || source.until != .75) {return 1;}
    if (source.accept(5, .52, .77, true, true) || source.until > .52) {return 1;}
    if (source.accept(6, .80, .80, true, true)) {return 1;}
    if (source.accept(0, .81, .95, false, true)) {return 1;}
  }
  std::cout << std::setprecision(17);
  const TerrainConfig terrain;
  PeopleTracker people;
  std::string action;
  while (std::cin >> action) {
    if (action == "slide") {
      XY half, physical;
      double h, margin, map_margin, limit;
      std::cin >> h >> half.x >> half.y >> physical.x >> physical.y >> margin >> map_margin >> limit;
      const auto cloud = points(), drops = points(), map = points();
      const auto best = choose_heading(cloud, half, margin, headings(false), physical,
        drops, half.norm() + sweep_padding, map, map_margin);
      std::cout << free_distance(cloud, h, half, margin, limit, physical) << ' ' <<
        free_distance(cloud, h, half, margin, limit) << ' ' <<
        drop_distance(drops, h, half.norm() + sweep_padding, limit) << ' ' <<
        mapped_distance(map, h, half, map_margin, limit) << ' ';
      if (best) {std::cout << best->heading << ' ' << best->distance;}
      else {std::cout << "none";}
      std::cout << '\n';
    } else if (action == "backup") {
      XY half;
      bool surround, fresh;
      double margin, distance, map_margin;
      std::cin >> surround >> fresh >> half.x >> half.y >> margin >> distance >> map_margin;
      const auto cloud = points(), drops = points(), map = points();
      std::cout << measured_reverse(cloud, surround, fresh, half, margin, distance, drops, map, map_margin) << '\n';
    } else if (action == "backup_grid") {
      Pose pose;
      XY half;
      double heading, distance, margin;
      std::cin >> pose.position.x >> pose.position.y >> pose.yaw >> heading >> distance >>
        half.x >> half.y >> margin;
      const auto clear = backup_grid_clear(grid(), pose, heading, distance, half, margin);
      std::cout << (clear ? int(*clear) : -1) << '\n';
    } else if (action == "floor") {
      XY half;
      Velocity v;
      double age;
      bool required;
      std::cin >> v.x >> v.y >> v.yaw >> half.x >> half.y >> age >> required;
      const auto patch = grid();
      const auto [scale, state] = floor_policy(patch.valid() ? &patch : nullptr, v, half, required,
        unknown_speed, terrain, {}, age);
      std::cout << scale << ' ' << int(state) << '\n';
    } else if (action == "guard") {
      Velocity v;
      XY half;
      double age;
      size_t count;
      std::cin >> v.x >> v.y >> v.yaw >> half.x >> half.y >> age >> count;
      Wheels wheels(count);
      for (auto & w : wheels) {std::cin >> w.pivot.x >> w.pivot.y >> w.offset >> w.lo >> w.hi;}
      const auto cloud = points(), drops = points();
      const auto limited = limit_twist(v, wheels);
      std::cout << limited.x << ' ' << limited.y << ' ' << limited.yaw << ' ' <<
        swept_limit(cloud, v, half, terrain, age) << ' ' <<
        wheel_swept_limit(cloud, v, wheels, terrain, age) << ' ' <<
        drop_motion_limit(drops, v, half.norm(), terrain) << '\n';
    } else if (action == "scan") {
      PeopleScan scan;
      double time;
      size_t count;
      std::cin >> time >> scan.angle >> scan.increment >> scan.minimum >> scan.maximum >>
        scan.pose.position.x >> scan.pose.position.y >> scan.pose.yaw >> count;
      scan.ranges.resize(count);
      for (auto & r : scan.ranges) {
        std::string value;
        std::cin >> value;
        r = std::stof(value);
      }
      std::cout << people.observe(std::make_shared<PeopleScan>(std::move(scan)), time);
      for (const auto & p : people.predictions(time)) {
        std::cout << ' ' << p.start.x << ' ' << p.start.y << ' ' << p.velocity.x << ' ' <<
          p.velocity.y << ' ' << p.radius << ' ' << p.valid_for << ' ' << p.confirmed;
      }
      std::cout << '\n';
    } else if (action == "confirm") {
      double time;
      std::cin >> time;
      people.confirm(points(), time);
    } else if (action == "view") {
      CameraView camera;
      XY half;
      double margin, voxel;
      bool stationary;
      std::cin >> camera.origin.x >> camera.origin.y >> camera.yaw >> camera.near >>
        camera.tangent >> half.x >> half.y >> margin >> voxel >> stationary;
      const auto cloud = points(), candidates = points(), laser = points();
      const auto targets = memory_blockers(cloud, candidates, {}, laser, half, margin, voxel, {.2, 0.});
      auto all = laser;
      all.insert(all.end(), cloud.begin(), cloud.end());
      all.insert(all.end(), targets.begin(), targets.end());
      std::cout << targets.size() << ' ';
      if (const auto plan = plan_view(targets, all, camera, half, margin, headings(false), stationary)) {
        std::cout << plan->heading << ' ' << plan->distance << ' ' << plan->yaw;
      } else {std::cout << "none";}
      std::cout << '\n';
    } else if (action == "map") {
      Pose pose;
      double radius;
      std::cin >> pose.position.x >> pose.position.y >> pose.yaw >> radius;
      const auto map = grid();
      if (const auto exit = nearest_free(map, pose)) {
        std::cout << exit->heading << ' ' << exit->distance;
      } else {std::cout << "none";}
      for (auto p : lethal_points(map, pose, radius)) {std::cout << ' ' << p.x << ' ' << p.y;}
      std::cout << '\n';
    } else if (action == "arc") {
      Pose start;
      XY half, swept;
      double curvature, voxel;
      std::cin >> curvature >> start.position.x >> start.position.y >> start.yaw >>
        half.x >> half.y >> swept.x >> swept.y >> voxel;
      const auto map = grid();
      const auto arc = points(), cloud = points(), candidates = points(), laser = points();
      if (const auto targets = projected_blockers(arc, curvature, start, map, half, swept,
        cloud, candidates, laser, voxel))
      {
        std::cout << targets->size();
        for (auto p : *targets) {std::cout << ' ' << p.x << ' ' << p.y;}
      } else {std::cout << "none";}
      std::cout << '\n';
    } else {return 1;}
  }
}

#include "recovery_view.hpp"
#include <iostream>
using namespace rover_autonomy::recovery;

void expect(bool value,const char * why) {if (!value) {throw std::runtime_error(why);}}

int main()
{
  try {
    const CameraView camera{{.21,0.},0.,.45,.70};
    const XY half{.32,.30};
    const Points targets{{-.14,-.17}};
    Points points=targets;
    for (double y = -.40; y <= .15; y += .025) {points.push_back({.44,y});}
    points.insert(points.end(),{{2.,0.},{0.,2.},{-2.,0.},{0.,-2.}});
    const auto plan=routed_view(targets,points,camera,half,.04,headings(false));
    expect(plan && plan->waypoints.size()>1,"bounded search finds a route around the end of a wall");
    XY previous{};
    for (auto next:plan->waypoints) {
      Points shifted; for (auto p:points) {shifted.push_back(p-previous);}
      const auto delta=next-previous;
      expect(free_distance(shifted,std::atan2(delta.y,delta.x),half,.04,delta.norm()) >= delta.norm()-1.e-6,
        "every route segment preserves the retained mark separation");
      previous=next;
    }
    expect(turn_clear(points,plan->yaw,half,.04,previous),"final turn clears its entire swept footprint");
    for (auto p:targets) {
      const auto constraints=camera.constraints(p-previous,plan->yaw);
      expect(*std::min_element(constraints.begin(),constraints.end())>=0.,"route ends at a camera viewpoint");
    }
    const Points closed{{.2,0.},{-.2,0.},{0.,.2},{0.,-.2}};
    expect(!plan_view({closed.front()},closed,camera,half,.04,headings(false),true),
      "enclosed footprint never gets an invented route");
    const Points visible{{.8,.1},{2.,0.},{0.,2.},{-2.,0.},{0.,-2.}};
    const auto moving=plan_view({visible.front()},visible,camera,half,.04,headings(false),true,true);
    expect(moving && moving->distance>=.06,"a moving inspection never plans a stationary pause");
    const Points overlap{{.05,.18}};
    const SlideGeometry escape(overlap,half,.04,.75);
    expect(escape.free(0.)==0.,"ordinary escapes still require strict separation");
    expect(escape.free(0.,{},true)==.75,"inspection can leave an overlap tangentially");
    expect(escape.free(pi/2,{},true)==0.,"inspection cannot deepen an overlap");
    const Points future{{.7,0.}};
    const Velocity slow{.12,0.,0.};
    const XY body{.255,.27};
    const auto monitor = monitor_polygon(body, half, .06);
    const Points expected{{.32,.24},{.32,-.24},{.26,-.30},{-.26,-.30},
      {-.32,-.24},{-.32,.24},{-.26,.30},{.26,.30}};
    expect(monitor.size() == expected.size(), "approach polygon has eight vertices");
    for (size_t i = 0; i < monitor.size(); ++i) {
      expect((monitor[i]-expected[i]).norm() < epsilon, "clockwise bevel preserves all four sides");
    }
    for (double cut : {0., -.01, .30, inf, std::nan("")}) {
      expect(monitor_polygon(body, half, cut).size() == 4, "disabled or unsafe cut keeps box");
    }
    for (XY active : {XY{.33,.27}, XY{.255,.31}, XY{.30,.29}, XY{.35,.34}}) {
      const auto polygon = monitor_polygon(active, half, .06);
      expect(polygon.size() == 8, "expanded footprint keeps eight vertices");
      const double x = polygon[0].x, y = polygon[7].y;
      expect(x >= std::max(active.x, half.x) && y >= std::max(active.y, half.y) &&
        std::abs(x-polygon[7].x-.06) < epsilon && std::abs(y-polygon[0].y-.06) < epsilon,
        "expanded footprint retains both sides and the configured bevel");
      const double diagonal = std::max(active.x, half.x) + std::max(active.y, half.y) - .06;
      expect(std::abs(x+polygon[0].y-std::max(diagonal, active.x+active.y)) < epsilon,
        "diagonal grows just enough to enclose the active corners");
      const auto legacy = monitor_polygon(active, half, 0.);
      expect(legacy.size() == 4 && legacy[0].x == std::max(active.x, half.x) &&
        legacy[0].y == std::max(active.y, half.y), "legacy keeps enclosing box");
    }
    expect(clears_memory({{.39,-.34},{.39,.34}},slow,body,half,.04,1.2),
      "a straight door passage preserves body margin and monitor clearance");
    expect(!clears_memory(future,slow,body,half,.04,1.2),
      "start a straight detour early even for a slow demand");
    expect(!clears_memory({{.39,-.305}},slow,body,half,.04,1.2),
      "body margin remains mandatory outside the monitor box");
    expect(!clears_memory({{.30,.34}},{.17,0.,.52},body,half,.04,1.2),
      "the rotating corner must still clear the door");
    for (double turn : {-.2,.2}) {
      double chosen=0.; bool committed=false;
      auto step=flowing_view(future,{.12,0.},half,.09,{},chosen,committed,.05,turn);
      expect(step && committed && step->y*turn>0.,"follow the commanded side between clear passages");
    }
    expect(view_curve_clear(future,slow,half,.04,slow.speed()*1.2),
      "a distant turn must not redirect an immediately clear demand");
    expect(!view_curve_clear({{.45,0.}},slow,half,.04,slow.speed()*1.2),
      "near retained occupancy requires intervention");
    expect(view_curve_clear({{.30,.385}},{.17,0.,0.},half,.04,.17*1.2) &&
      !view_curve_clear({{.30,.385}},{.17,0.,.52},half,.04,.17*1.2),
      "account for the rotating front corner");
    expect(SlideGeometry(future,half,.04,.75).free(0.,{},true)<.75,
      "tangential escape never permits a future intersection");
    expect(memory_blockers({{1.,0.},{1.1,.38}},{{1.,0.}},{},{{1.1,-.38}},
        half,.09,.05,{2.5,0.}).size()==1,
      "independent depth and laser returns cannot cancel a retained blocker");
    // E slipper replay: a scan corner grazes the stand-off while the swept
    // body and retained shoe stay fixed. It must not alternate drive direction.
    const Wheels narrow{{{},0.,-15*pi/180,15*pi/180}};
    const XY demand{.115563,-.012475};
    double side=0.; bool lateral=false;
    for (double corner_y : {.40,.336331,.40,.336331}) {
      const Points scene{{.34106,corner_y},{0.,-.31},{.7,0.}};
      const auto v=flowing_view(scene,demand,half,.09,narrow,side,lateral,.05);
      expect(v && v->x>0. && std::abs(v->speed()-demand.norm())<1.e-9,
        "stand-off scan changes preserve forward motion and speed");
      expect(SlideGeometry(scene,half,epsilon,.75).free(std::atan2(v->y,v->x),{},true)
          >= std::max(.02,.2*v->speed()),
        "forward fallback still clears the swept body for its minimum step");
    }
    side=0.; lateral=false;
    const auto retreat=flowing_view({{.33,0.},{0.,-.31}},demand,half,.09,
      narrow,side,lateral,.05);
    expect(retreat && retreat->x<0.,"a body-blocked forward step still requires retreat");
    side=0.; lateral=false;
    const auto close=flowing_view({{.35,0.},{0.,-.31}},demand,half,.09,
      narrow,side,lateral,.05);
    expect(close && close->x<0.,"fallback cannot deepen an existing stand-off overlap");
    std::cout << "view routes preserve segment/turn clearance and moving inspections\n";
  } catch(const std::exception & error) {std::cerr<<error.what()<<'\n'; return 1;}
}

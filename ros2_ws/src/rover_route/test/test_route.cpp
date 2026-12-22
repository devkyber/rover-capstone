#include "../src/route.hpp"
#include <iostream>
using namespace rover_route;
#define CHECK(condition) if (!(condition)) {std::cerr << "failed line " << __LINE__ << '\n'; return 1;}
int main()
{
  Path scene;
  for (int i=0; i<250; ++i) {scene.push_back({.05*(i%13),.05*((i*7)%19)});}
  Nearest nearest(scene);
  for (int j=-30; j<=60; ++j) {
    Point p{j*.021, .34-j*.005};
    double exact = .4*.4;
    for (auto m : scene) {exact=std::min(exact,(p-m).squared());}
    CHECK(std::abs(nearest.squared(p, .4*.4)-exact) <= 4*std::numeric_limits<double>::epsilon()*exact)
  }
  DepthEvidence e;
  e.observe(1000000000);
  CHECK(!e.support(1300000000,true))
  CHECK(!e.support(1500000000,true))
  CHECK(!e.support(1500000000,true))
  CHECK(!e.support(1700000000,false))
  CHECK(!e.support(1900000000,true))
  e.observe(1900000000);
  CHECK(!e.support(2100000000,true))
  CHECK(!e.support(2300000000,true))
  CHECK(e.support(2500000000,true))
  CHECK(!e.support(3500000000,true))
  Path through{{1.,.02},{1.,.01},{1.,0.},{1.,-.01}};
  CHECK(observed_free({.3,0},.05,{0,0},through))
  CHECK(!observed_free({.3,0},.05,{0,0},{}))
  CHECK(!observed_free({.3,0},.05,{0,0},{{25,0},{25,.01},{25,-.01}}))
  through.push_back({.30,.02});
  CHECK(!observed_free({.3,0},.05,{0,0},through))
  Grid grid{{-1,-1}, .05, 80, 60, std::vector<uint8_t>(4800,0)};
  Path raw{{0,0},{.5,0},{1,0},{1.5,0}};
  CHECK(improve(grid,raw,.27,{}).empty())
  auto local = improve(grid,raw,.27,{}, {},0.,{},{{.75,.21}},.37);
  CHECK(!local.empty() && local[local.size()/2].y < -.17)
  CHECK((local.front()-raw.front()).norm()==0 && (local.back()-raw.back()).norm()==0)
  CHECK(grid.obstacles().empty())
  auto mirrored = improve(grid,raw,.27,{}, {},0.,{},{{.75,-.21}},.37);
  CHECK(!mirrored.empty() && mirrored[mirrored.size()/2].y > .17)
  CHECK(improve(grid,raw,.27,{}, {},0.,{},{{.75,1.5}},.37).empty())
  auto away = improve(grid,raw,.27,{},{{.65,-.25}},.46);
  CHECK(!away.empty() && away[away.size()/2].y > .25)
  CHECK(improve(grid,raw,.27,away,{},.46).empty())
  grid.costs[18*80+32] = 254;
  auto curve = improve(grid,raw,.27,{});
  CHECK(curve.size() > 3 && curve[curve.size()/2].y > .2)
  CHECK((curve.front()-raw.front()).norm() == 0 && (curve.back()-raw.back()).norm() == 0)
  auto again = improve(grid,raw,.27,curve);
  CHECK(!again.empty() && again[again.size()/2].y > .2)
  Path distant{{0,0},{0,0},{.5,0},{1,0},{1.5,0},{2,0},{2.4,0},{2.7,.06},{3.,.12}};
  auto cut = prefix_end(distant);
  CHECK(cut == 6)
  auto onward = distant[cut+1]-distant[cut];
  auto segment = improve(grid, Path(distant.begin(), distant.begin()+cut+1), .27, {}, {}, 0, onward);
  CHECK(segment.size() > 3 && (segment.back()-distant[cut]).norm() < 1.e-9)
  auto tangent = segment.back()-segment[segment.size()-2];
  CHECK(tangent.dot(onward) > .99*tangent.norm()*onward.norm())
  for (auto p : segment) {CHECK(grid.free(p))}
  CHECK(prefix_end({}) == 0)
  CHECK(improve(grid, raw, .27, {}, {}, 0, {-1.,0.}).empty())
  for (int x=0; x<80; ++x) {grid.costs[21*80+x] = 255;}
  auto right = improve(grid,raw,.27,curve);
  CHECK(right.empty() || right[right.size()/2].y < .05)
  for (int y=0; y<60; ++y) {grid.costs[y*80+32] = 254;}
  CHECK(improve(grid,raw,.27,{}).empty())
  CHECK(improve(grid,{},.27,{}).empty())
  // Staggered chair legs beside a clear lane. The accepted centreline
  // threads the points but leaves no room for the vehicle.
  for (int sign : {-1,1}) {
    Grid room{{-1,-2},.05,120,80,std::vector<uint8_t>(9600,0)};
    Path direct;
    for (int i=0; i<=80; ++i) {direct.push_back({i*.05,0.});}
    CHECK(passage(room,direct,.4).empty())
    for (int col : {33,44,62,73}) {
      for (int i=0; i<=8; ++i) {room.costs[(40+sign*(i+1))*120+col]=254;}
    }
    auto original=room.costs;
    size_t joined=0;
    auto around=refine(room,direct,.28,{}, {},0.,{},.4,joined);
    CHECK(joined==direct.size()-1)
    CHECK(!around.empty() && around[around.size()/2].y*sign<-.25)
    CHECK((around.front()-direct.front()).norm()==0 && (around.back()-direct.back()).norm()==0)
    CHECK(original==room.costs)
    for (auto p:around) {CHECK(room.free(p))}
    for (int y=0; y<80; ++y) {room.costs[y*120+62]=255;}
    CHECK(passage(room,direct,.4).empty())
  }
  return 0;
}

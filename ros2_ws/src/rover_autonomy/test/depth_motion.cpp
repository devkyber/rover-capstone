// Closed-loop contract simulation: native perception and swept guards, with a
// deterministic swerve path follower standing in for Nav2. This does not qualify
// MPPI, DDS, actuator latency or the full ROS simulator.
#include "depth_scene.hpp"

void run(double face, bool blackout, bool remove)
{
  d::Config cfg;
  d::Pipeline pipeline(cfg,3,d::XY(.21,.26),false);
  r::TerrainConfig terrain;
  r::Wheels wheels;
  for (const auto & w : d::self_wheel_geometry) {
    wheels.push_back({{w[0],w[1]},w[2],d::radians(w[3]),d::radians(w[4])});
  }
  d::XY position(-1.5,0.);
  double yaw = 0.;
  constexpr double dt = .1, speed = .12;
  bool detected = false, arrived = false, crossed_vacancy = false, withdrawn = false;
  int contacts = 0, stopped = 0, stop_go = 0, idle = 0, steps = 0;
  int unobstructed_after_removal = 0;

  double min_clearance = 10.;
  r::XY previous{};
  std::vector<double> jerk_x, jerk_y;
  r::XY acceleration{};
  for (int i = 0; i < 650; ++i) {
    const bool present = !remove || position.x() < -.65;
    const bool blind = blackout && position.x() > .1 && position.x() < 1.45;
    const auto frame = capture(1.+i*dt,position,face,yaw,present,blind);
    const auto result = pipeline.update(frame);
    auto objects = pipeline.memory().snapshot();
    detected |= std::any_of(objects.begin(),objects.end(),[](const auto & p) {
      return (p-d::XY(1.,0.)).norm() < .2;
    });
    if (!present && !blind) {++unobstructed_after_removal;}
    // The mock planner keeps the smoothly offset route through inspection
    // uncertainty. Only positive withdrawal lets a removed shoe's route cross.
    const auto inspection = pipeline.memory().inspect_floor(frame,result.evidence);
    const bool remembered = std::any_of(inspection.begin(),inspection.end(),[](const auto & p) {
      return std::hypot(p[0]-1.,p[1]) < .2;
    });
    withdrawn |= remove && detected && !remembered;
    const bool avoid = detected && !withdrawn;
    if (detected && !avoid) {
      require(unobstructed_after_removal >= 2,"crossing requires two floor captures");
    }
    const double dx = position.x()-1.;
    const double y = avoid ? .70*std::exp(-dx*dx/(2*.9*.9)) : 0.;
    const double slope = avoid ? -dx*y/(.9*.9) : 0.;
    const double heading = std::atan2(speed*slope+.6*(y-position.y()),speed);
    r::Velocity wanted{speed,0.,std::clamp(1.5*r::wrap(heading-yaw),-.25,.25)};
    wanted = r::limit_twist(wanted,wheels);
    r::Points guard;
    for (auto p : result.guard.braking.points) {guard.push_back({p.x(),p.y()});}
    double scale = r::swept_limit(guard,wanted,{.32,.30},terrain,0.);
    scale = std::min(scale,r::wheel_swept_limit(guard,wanted,wheels,terrain,0.));
    r::Points drops;
    for (auto p : pipeline.memory().drop_snapshot()) {
      const auto local = frame.base.local(d::XYZ(p.x(),p.y(),.1));
      drops.push_back({local.x(),local.y()});
    }
    scale = std::min(scale,r::drop_motion_limit(drops,wanted,std::hypot(.32,.30),terrain));
    const r::Velocity command{wanted.x*scale,wanted.y*scale,wanted.yaw*scale};
    const auto world = r::rotate({command.x,command.y},yaw+.5*dt*command.yaw);
    position += dt*d::XY(world.x,world.y);
    yaw += dt*command.yaw;
    const double gap_x = std::abs(position.x()-1.)-.1-(.21*std::abs(std::cos(yaw))+.26*std::abs(std::sin(yaw)));
    const double gap_y = std::abs(position.y())-.06-(.26*std::abs(std::cos(yaw))+.21*std::abs(std::sin(yaw)));
    crossed_vacancy |= remove && !present && gap_x < 0. && gap_y < 0.;
    if (present) {
      min_clearance = std::min(min_clearance,std::max(gap_x,gap_y));
      contacts += gap_x < 0. && gap_y < 0.;
    }
    const bool still = command.speed() < .03;
    stopped += still; idle = still ? idle+1 : 0;
    stop_go += idle == 10;
    const r::XY next_accel{(world.x-previous.x)/dt,(world.y-previous.y)/dt};
    if (i > 2) {
      const auto jerk = r::rotate((next_accel-acceleration)*(1/dt),-yaw);
      jerk_x.push_back(std::abs(jerk.x)); jerk_y.push_back(std::abs(jerk.y));
    }
    acceleration = next_accel; previous = world; ++steps;
    if (position.x() >= 2.6) {arrived = true; break;}
  }
  auto p95 = [](std::vector<double> values) {
    std::sort(values.begin(),values.end()); return values[size_t(.95*(values.size()-1))];
  };
  require(detected,"simulation must actually confirm the shoe before avoidance");
  require(arrived,"simulation must finish rather than idle indefinitely");
  // Incomplete floor coverage may leave a removed shoe unresolved. Keep
  // flowing around it; only verified withdrawal permits crossing its old site.
  require(!remove || withdrawn || !crossed_vacancy,"unverified vacancy was crossed");
  require(contacts == 0,"shoe contact");
  require(double(stopped)/steps < .05,"stopped fraction exceeds acceptance");
  require(stop_go == 0,"stop-and-go segment exceeds one second");
  std::cout << "face=" << face << " blackout=" << blackout << " removed=" << remove <<
    " contacts=" << contacts << " stopped=" << double(stopped)/steps << " stop_go=" << stop_go <<
    " withdrawn=" << withdrawn << " crossed=" << crossed_vacancy << " clearance=" << min_clearance << " jerk_p95=" << p95(jerk_x) << ',' << p95(jerk_y) << '\n';
}

int main()
{
  try {
    for (double face : {1.,-1.}) {
      run(face,false,false); run(face,true,false); run(face,false,true);
    }
  } catch (const std::exception & error) {std::cerr << error.what() << '\n'; return 1;}
}

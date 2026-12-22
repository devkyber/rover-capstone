#include <cmath>
#include <cstdlib>
#include <iostream>

#include "../src/people_cost.hpp"

using rover_mppi::PersonCost;
using rover_mppi::PersonCostConfig;
using rover_mppi::PersonTrack;
using rover_mppi::XY;

namespace
{
constexpr float dt = 0.1f;
constexpr std::size_t steps = 20;

PersonCost prepare(PersonTrack track)
{
  PersonCost person;
  rover_mppi::prepare_person(person, track, {1.0f, 0.0f}, 0.35f, dt, steps, PersonCostConfig{});
  return person;
}

float rollout(const PersonCost & person, XY start, XY velocity)
{
  return rover_mppi::person_trajectory_cost(person, [=](std::size_t t) {
    return start + velocity * ((t + 1) * dt);
  });
}

void check(bool passed, const char * description)
{
  if (!passed) {
    std::cerr << description << '\n';
    std::exit(1);
  }
}
}  // namespace

int main()
{
  const PersonCost crossing = prepare({{0.22f, -1.0f}, {0.0f, 1.0f}, 0.1f, false});
  check(std::abs(crossing.positions.front().y + 0.9f) < 1e-6f, "column zero must be one step ahead");
  const float straight = rollout(crossing, {0.0f, 0.0f}, {0.18f, 0.0f});
  const float slowed = rollout(crossing, {0.0f, 0.0f}, {0.10f, 0.0f});
  check(slowed < straight, "slowing early should leave more room for the crossing");
  check(rollout(crossing, {0.0f, -1.0f}, {0.18f, 0.0f}) < straight,
    "same spatial crossing after the person clears should cost less");
  check(rover_mppi::person_step_cost(crossing, {0.0f, -0.7f}) <
    rover_mppi::person_step_cost(crossing, {0.0f, 0.7f}), "prefer crossing behind the person");
  check(rover_mppi::person_step_cost(crossing, {0.0f, 0.96f}) == 0.0f,
    "zero cost beyond the comfort margin");
  check(rover_mppi::person_step_cost(crossing, {0.0f, -0.5f}) >
    3.0f * rover_mppi::person_step_cost(crossing, {0.0f, -0.82f}),
    "the minimum margin must steepen the cost");
  const PersonCost confirmed = prepare({{0.22f, -1.0f}, {0.0f, 1.0f}, 0.1f, true});
  check(rover_mppi::person_step_cost(confirmed, {0.0f, 0.96f}) > 0.0f &&
    rover_mppi::person_step_cost(confirmed, {0.0f, 1.08f}) == 0.0f,
    "RGB confirmation must widen the comfort margin");

  const PersonCost head_on = prepare({{1.4f, 0.0f}, {-0.65f, 0.0f}, 0.1f, false});
  const float right = rollout(head_on, {0.0f, 0.0f}, {0.10f, -0.12f});
  const float left = rollout(head_on, {0.0f, 0.0f}, {0.10f, 0.12f});
  check(right < left && left < rollout(head_on, {0.0f, 0.0f}, {0.10f, 0.0f}),
    "head-on sidestep should improve clearance, with a right-side preference");

  const PersonCost slow_walker = prepare({{0.65f, 0.0f}, {0.11f, 0.0f}, 0.1f, false});
  check(rollout(slow_walker, {0.0f, 0.0f}, {0.18f, -0.12f}) <
    rollout(slow_walker, {0.0f, 0.0f}, {0.18f, 0.0f}),
    "overtaking with lateral clearance should cost less than closing in the same lane");
  check(rollout(slow_walker, {0.0f, 0.0f}, {0.10f, 0.0f}) <
    rollout(slow_walker, {0.0f, 0.0f}, {0.18f, 0.0f}), "prefer following to crowding");

  const PersonCost parked = prepare({{0.6f, 0.25f}, {0.0f, 0.0f}, 0.1f, true});
  check(rollout(parked, {0.0f, 0.0f}, {0.18f, 0.0f}) == 0.0f &&
    rollout(parked, {0.0f, 0.0f}, {0.10f, -0.12f}) == 0.0f,
    "a parked person should leave the dynamic cost unchanged");
  std::cout << "Crossing, head-on, overtaking and parked-person checks passed\n";
}

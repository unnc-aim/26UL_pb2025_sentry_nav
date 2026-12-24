// SPDX-License-Identifier: Apache-2.0
#include <cstdlib>
#include <iostream>
#include <limits>

#include "fake_vel_transform/braking_guard.hpp"

using fake_vel_transform::BrakingGuard;
using fake_vel_transform::GuardConfig;
using fake_vel_transform::XY;

void check(bool condition, const char * label)
{
  if (!condition) {
    std::cerr << label << std::endl;
    std::exit(1);
  }
}

int main()
{
  GuardConfig cfg;
  BrakingGuard guard(cfg);
  const XY forward{1, 0}, still{0, 0};
  const std::vector<XY> clear{{0, 3}};
  const auto step = [&](int stamp) { return guard.scale(forward, still, clear, stamp, 0, 0); };
  check(
    step(1) == 0 && step(1) == 0 && step(2) == 0 && step(3) == 1, "Three distinct fresh frames");
  check(guard.coversRange(.2, 5.), "Sensor covers braking range");
  check(!guard.coversRange(.3, 5.), "Blind spot at body");
  check(!guard.coversRange(.2, 1.), "Insufficient range");
  const double cap = guard.limit(cfg.visibility);
  check(
    std::abs(cap * cap / (2 * cfg.braking) + cap * cfg.reaction + cfg.margin - cfg.visibility) <
      1e-9,
    "Braking budget");
  check(std::abs(guard.scale({3, 4}, still, clear, 4, 0, 0) * 5 - cap) < 1e-9, "Vector cap");
  check(guard.scale({-1, 0}, still, {{.38, 0}}, 5, 0, 0) == 1, "Reverse away from wall");
  const auto slow = guard.scale({0, -1}, still, {{0, -.55}}, 6, 0, 0);
  check(slow > 0 && slow < 1, "Sideways slowdown");
  check(guard.scale({0, 1}, {1.7, 0}, {{.6, 0}}, 7, 0, 0) == 0, "Momentum on direction change");
  check(guard.scale(forward, {.2, 0}, clear, 8, 0, 0) == 0, "Hold until stationary");
  check(step(9) == 0 && step(10) == 0 && step(11) == 1, "Recovery");
  check(guard.scale(forward, still, clear, 12, .2, 0) == 0, "Stale scan");
  check(step(13) == 0 && step(14) == 0 && step(15) == 1, "Reset after stale scan");
  check(guard.scale(forward, still, clear, 16, 0, .2) == 0, "Stale odometry");
  cfg.release_scans = 1;
  BrakingGuard single(cfg);
  check(single.scale(forward, still, {}, 1, 0, 0) == 0, "No returns");
  check(single.scale(forward, still, clear, 2, -.1, 0) == 0, "Future scan");
  check(single.scale(forward, still, {{0, .2}}, 3, 0, 0) == 0, "Inside footprint");
  check(single.scale({NAN, 0}, still, clear, 4, 0, 0) == 0, "Invalid command");
  check(single.scale(forward, {0, INFINITY}, clear, 5, 0, 0) == 0, "Invalid velocity");
  check(single.scale(forward, still, {{0, NAN}}, 6, 0, 0) == 0, "Invalid obstacle");
  BrakingGuard timed(GuardConfig{});
  int64_t stamp = 1000000000;
  const auto frame = [&](XY v, bool blocked = false) {
    stamp += 50000000;
    timed.observeOdometry(v, stamp);
    return timed.scale(forward, v, blocked ? std::vector<XY>{{.29, 0}} : clear, stamp, 0, 0);
  };
  for (int i = 0; i < 24; ++i) {
    check(frame({.06, 0}) == 0, "No release during slow translation");
  }
  for (int i = 0; i < 20; ++i) {
    check(frame(still, true) == 0, "No release while blocked");
  }
  for (int i = 0; i < 10; ++i) {
    check(frame({0, i % 2 ? -.09 : .09}) == 0, "Raw motion veto on release");
  }
  check(frame(still) > 0, "Release after stationary evidence and low raw speed");
  check(timed.scale(forward, {1.5, 0}, {{.6, 0}}, stamp, 0., 0.) == 0,
    "Raw emergency braking unaffected");
  for (int i = 0; i < 7; ++i) check(frame(still) == 0, "Wait for new stationary window");
  for (int i = 1; i <= 6; ++i) {
    check(timed.scale(forward, still, clear, stamp + i, 0., 0.) == 0,
      "Repeated odometry cannot release");
  }
  check(frame({.3, 0}) == 0, "Acceleration cancels pending release");
  check(frame(still) == 0, "Motion resets evidence");
  stamp += 250000000;
  check(frame(still) == 0, "Sensor gap holds output");
  for (int i = 0; i < 15; ++i) frame(still);
  check(frame(still) > 0, "Fresh input recovers");
  check(timed.scale(forward, still, clear, stamp - 1, 0., 0.) == 0, "Out-of-order scan");
  timed.observeOdometry(still, stamp - 1);
  check(frame(still) == 0, "Out-of-order odometry");
  cfg.braking = 0;
  try {
    BrakingGuard invalid(cfg);
    return 1;
  } catch (const std::invalid_argument &) {
    return 0;
  }
}

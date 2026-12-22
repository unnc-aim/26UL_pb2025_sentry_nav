// SPDX-License-Identifier: Apache-2.0
#ifndef FAKE_VEL_TRANSFORM__BRAKING_GUARD_HPP_
#define FAKE_VEL_TRANSFORM__BRAKING_GUARD_HPP_

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <limits>
#include <deque>
#include <stdexcept>
#include <vector>

namespace fake_vel_transform
{
struct XY
{
  double x, y;
  double speed() const { return std::hypot(x, y); }
};

struct GuardConfig
{
  // Net clearance measured from the body, not a center-to-center sensor range.
  double radius = 0.24;
  double margin = 0.08;
  double braking = 2.5;
  double reaction = 0.32;
  double visibility = 1.25;
  double max_age = 0.15;
  int release_scans = 3;
};

class BrakingGuard
{
public:
  explicit BrakingGuard(GuardConfig c) : config_(c)
  {
    for (double v : {c.radius, c.margin, c.braking, c.reaction, c.visibility, c.max_age}) {
      if (!std::isfinite(v) || v <= 0.0) {
        throw std::invalid_argument("Invalid braking guard configuration");
      }
    }
    if (c.release_scans < 1 || c.visibility <= c.margin || c.max_age > c.reaction) {
      throw std::invalid_argument("Inconsistent braking guard margins or timing");
    }
  }

  // Solve v * delay + v^2 / (2 * braking) <= available travel.
  double limit(double travel) const
  {
    const double d = std::max(0.0, travel - config_.margin);
    const double ad = config_.braking * config_.reaction;
    return std::sqrt(ad * ad + 2.0 * config_.braking * d) - ad;
  }

  bool coversRange(double low, double high) const
  {
    return std::isfinite(low) && std::isfinite(high) && low >= 0 && low <= config_.radius &&
           high >= config_.visibility + config_.radius;
  }

  // Use timestamped horizontal velocities in odom axes only. Integrating
  // before taking the norm cancels differencing noise without filtering
  // the instantaneous velocity used for emergency braking.
  void observeOdometry(XY v, int64_t stamp)
  {
    timed_ = true;
    if (stamp <= 0 || !std::isfinite(v.speed()) || stamp < odom_stamp_) {
      invalidate();
      odom_stamp_ = 0;
      return;
    }
    if (stamp == odom_stamp_) return;
    const double dt = (stamp - odom_stamp_) * 1.e-9;
    const bool gap = odom_stamp_ == 0 || dt > config_.max_age;
    odom_stamp_ = stamp;
    if (gap) {
      invalidate();
      return;
    }
    if (!held_) return;
    if (v.speed() > 0.20) {
      invalidate();
      return;
    }
    history_.push_back({stamp, dt, v});
    while (!history_.empty() && stamp - history_.front().stamp >= 350000000LL) {
      history_.pop_front();
    }
    double span = 0., recent = 0.;
    XY sum{}, tail{};
    for (const auto & sample : history_) {
      const double x = sample.v.x * sample.dt, y = sample.v.y * sample.dt;
      sum.x += x;
      sum.y += y;
      span += sample.dt;
      if (stamp - sample.stamp < 120000000LL) {
        tail.x += x;
        tail.y += y;
        recent += sample.dt;
      }
    }
    stationary_ = history_.size() >= 5 && span >= .30 && recent >= .09 &&
      sum.speed() <= .04 * span && tail.speed() <= .08 * recent;
    if (!stationary_) clear_scans_ = 0;
  }

  void invalidate()
  {
    counted_odom_ = 0;
    history_.clear();
    stationary_ = false;
    held_ = true;
    clear_scans_ = 0;
  }

  const char * lastRejectReason() const { return reject_reason_; }
  bool isHeld() const { return held_; }
  bool isStationary() const { return stationary_; }
  int clearScans() const { return clear_scans_; }

  // All vectors are in the nonrotating, robot-centered fake frame. The caller
  // applies this factor before the hardware sign conversion. Zero is a full stop.
  double scale(
    XY command, XY measured, const std::vector<XY> & points, int64_t scan_stamp, double scan_age,
    double odom_age)
  {
    const double speed = measured.speed();
    const double request = command.speed();
    if (!fresh(scan_age)) {
      reject_reason_ = "stale_scan";
      invalidate();
      return 0.0;
    }
    if (!fresh(odom_age)) {
      reject_reason_ = "stale_odom";
      invalidate();
      return 0.0;
    }
    if (!std::isfinite(speed) || !std::isfinite(request) || scan_stamp <= 0) {
      reject_reason_ = "invalid_input";
      invalidate();
      return 0.0;
    }
    if (points.empty()) {
      reject_reason_ = "empty_scan";
      invalidate();
      return 0.0;
    }
    const bool new_scan = scan_stamp != last_stamp_;
    if (scan_stamp < last_stamp_) {
      reject_reason_ = "scan_out_of_order";
      invalidate();
      last_stamp_ = scan_stamp;
      return 0.;
    }
    if (timed_ && last_stamp_ && (scan_stamp - last_stamp_) * 1.e-9 > config_.max_age) {
      invalidate();
    }
    last_stamp_ = scan_stamp;
    const double inf = std::numeric_limits<double>::infinity();
    double requested_gap = inf;
    double moving_gap = inf;
    for (const auto & p : points) {
      if (
        !std::isfinite(p.x) || !std::isfinite(p.y) ||
        p.x * p.x + p.y * p.y <= config_.radius * config_.radius) {
        reject_reason_ = "inside_radius";
        invalidate();
        return 0.0;
      }
      requested_gap = std::min(requested_gap, contact(p, command, request));
      moving_gap = std::min(moving_gap, contact(p, measured, speed));
    }
    // Do not assume that a new sideways or reverse command cancels momentum.
    if (speed > limit(moving_gap) || requested_gap <= config_.margin) {
      reject_reason_ = (speed > limit(moving_gap)) ? "moving_braking_limit" : "requested_margin";
      invalidate();
      return 0.0;
    }
    if (held_) {
      if (timed_) {
        if (new_scan && stationary_ && odom_stamp_ > counted_odom_) {
          counted_odom_ = odom_stamp_;
          clear_scans_ = std::min(config_.release_scans, clear_scans_ + 1);
          // Also require a low instantaneous reading at actual release.
          if (clear_scans_ >= config_.release_scans && speed <= .05) held_ = false;
        }
      } else if (speed > 0.05) {
        clear_scans_ = 0;
      } else if (new_scan && ++clear_scans_ >= config_.release_scans) {
        held_ = false;
      }
      if (held_) {
        reject_reason_ = timed_
          ? (!stationary_ ? "held_wait_stationary"
             : (clear_scans_ < config_.release_scans ? "held_wait_scans" : "held_wait_low_speed"))
          : "held_untimed";
        return 0.0;
      }
    }
    reject_reason_ = "ok";
    const double cap = limit(std::min(config_.visibility, requested_gap));
    return request > cap ? cap / request : 1.0;
  }

private:
  bool fresh(double age) const { return age >= 0.0 && age <= config_.max_age; }

  double contact(XY point, XY v, double speed) const
  {
    const double inf = std::numeric_limits<double>::infinity();
    if (speed < 1e-6) {
      return inf;
    }
    const double along = (point.x * v.x + point.y * v.y) / speed;
    const double across = (point.y * v.x - point.x * v.y) / speed;
    const double half_sq = config_.radius * config_.radius - across * across;
    return along > 0 && half_sq >= 0 ? along - std::sqrt(half_sq) : inf;
  }

  struct Sample {int64_t stamp; double dt; XY v;};
  std::deque<Sample> history_;
  int64_t odom_stamp_{0}, counted_odom_{0};
  bool timed_{false}, stationary_{false};
  GuardConfig config_;
  int64_t last_stamp_{0};
  int clear_scans_{0};
  bool held_{true};
  const char * reject_reason_{"init"};
};
}  // namespace fake_vel_transform
#endif

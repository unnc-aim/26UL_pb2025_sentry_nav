// Navigation preview only. The angles are in the odometry frame.
#ifndef FAKE_VEL_TRANSFORM__NAVIGATION_HEADING_HPP_
#define FAKE_VEL_TRANSFORM__NAVIGATION_HEADING_HPP_

#include <algorithm>
#include <cmath>
#include <cstdint>

namespace fake_vel_transform
{
class NavigationHeading
{
public:
  void reset() { *this = NavigationHeading{}; }

  void observe(int64_t now, int64_t odom_stamp, double yaw)
  {
    if (!fresh(now, odom_stamp) || !std::isfinite(yaw)) {
      reset();
      return;
    }
    if (odom_stamp < odom_stamp_ || !fresh(now, odom_stamp_)) {
      reset();
    }
    odom_stamp_ = odom_stamp;
    measured_ = yaw;
  }

  // Nav2's virtual frame has the odometry axes. Sample it before rotating or
  // scaling the chassis velocity. Repeated samples do not advance the clock.
  void command(int64_t stamp, double vx, double vy)
  {
    const double speed = std::hypot(vx, vy);
    if (!fresh(stamp, odom_stamp_) || !std::isfinite(speed) || stamp < command_stamp_) {
      reset();
      return;
    }
    if (stamp == command_stamp_) {
      return;
    }
    if (command_stamp_ && stamp - command_stamp_ >= TIMEOUT_NS) {
      command_stamp_ = 0;
    }
    if (!command_stamp_) {
      if (speed < MIN_SPEED) {
        return;
      }
      heading_ = measured_;
      rate_ = 0.;
      tick_stamp_ = stamp;
    }
    if (speed >= MIN_SPEED) {
      destination_ = std::atan2(vy, vx);
    }
    command_stamp_ = stamp;
  }

  bool sample(int64_t now, double & heading)
  {
    if (!command_stamp_) {
      return false;
    }
    if (
      now < tick_stamp_ || now < command_stamp_ || now - tick_stamp_ >= TIMEOUT_NS ||
      !fresh(now, command_stamp_) || !fresh(now, odom_stamp_)) {
      reset();
      return false;
    }
    if (now == tick_stamp_) {
      return false;
    }
    const double dt = (now - tick_stamp_) * 1e-9;
    tick_stamp_ = now;
    const double error = wrap(destination_ - heading_);
    double desired = 0.;
    if (std::abs(error) > TOLERANCE) {
      const double limit = std::sqrt(2. * ACCELERATION * (std::abs(error) - TOLERANCE));
      desired = std::copysign(std::fmin(MAX_RATE, std::fmax(MIN_RATE, limit)), error);
    }
    const double step = dt * ACCELERATION;
    rate_ += std::min(step, std::max(-step, desired - rate_));
    heading_ = wrap(heading_ + dt * rate_);
    heading = heading_;
    return true;
  }

private:
  // RMSim aim_sentry/navigation-follow.json, SHA-256 07e9b6f8676101ae...
  static constexpr int64_t TIMEOUT_NS = 250000000;
  static constexpr double MIN_SPEED = 0.03;
  static constexpr double TOLERANCE = 0.02;
  static constexpr double ACCELERATION = 8.0;
  static constexpr double MIN_RATE = 0.3;
  static constexpr double MAX_RATE = 3.0;

  static bool fresh(int64_t now, int64_t stamp)
  {
    return now > 0 && stamp > 0 && now - stamp >= -50000000 && now - stamp < TIMEOUT_NS;
  }
  static double wrap(double a) { return std::atan2(std::sin(a), std::cos(a)); }

  int64_t odom_stamp_{0};
  int64_t command_stamp_{0};
  int64_t tick_stamp_{0};
  double measured_{0.};
  double destination_{0.};
  double heading_{0.};
  double rate_{0.};
};
}  // namespace fake_vel_transform

#endif  // FAKE_VEL_TRANSFORM__NAVIGATION_HEADING_HPP_

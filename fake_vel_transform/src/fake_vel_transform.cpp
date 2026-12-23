// Copyright 2025 Lihan Chen
//
// Licensed under the Apache License, Version 2.0 (the "License");
// you may not use this file except in compliance with the License.
// You may obtain a copy of the License at
//
//     http://www.apache.org/licenses/LICENSE-2.0
//
// Unless required by applicable law or agreed to in writing, software
// distributed under the License is distributed on an "AS IS" BASIS,
// WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
// See the License for the specific language governing permissions and
// limitations under the License.

#include "fake_vel_transform/fake_vel_transform.hpp"

#include <algorithm>
#include <cmath>
#include <stdexcept>

#include "rclcpp/create_timer.hpp"
#include "tf2/utils.hpp"
#include "tf2_geometry_msgs/tf2_geometry_msgs.hpp"

namespace fake_vel_transform
{

FakeVelTransform::FakeVelTransform(const rclcpp::NodeOptions & options)
: Node("fake_vel_transform", options)
{
  RCLCPP_INFO(get_logger(), "Start FakeVelTransform!");

  this->declare_parameter<std::string>("robot_base_frame", "gimbal_link");
  this->declare_parameter<std::string>("fake_robot_base_frame", "gimbal_link_fake");
  this->declare_parameter<std::string>("odom_topic", "odom");
  this->declare_parameter<std::string>("cmd_spin_topic", "cmd_spin");
  this->declare_parameter<std::string>("input_cmd_vel_topic", "");
  this->declare_parameter<std::string>("output_cmd_vel_topic", "");
  this->declare_parameter<float>("init_spin_speed", 0.0);
  this->declare_parameter<double>("translation_scale", 1.0);
  max_odom_age_ = this->declare_parameter<double>("max_odom_age", 0.5);
  yaw_prediction_horizon_ = this->declare_parameter<double>("yaw_prediction_horizon", 0.0);
  if (
    !std::isfinite(yaw_prediction_horizon_) || yaw_prediction_horizon_ < 0.0 ||
    yaw_prediction_horizon_ > max_odom_age_) {
    throw std::invalid_argument("Invalid yaw prediction horizon");
  }

  this->get_parameter("robot_base_frame", robot_base_frame_);
  this->get_parameter("fake_robot_base_frame", fake_robot_base_frame_);
  this->get_parameter("odom_topic", odom_topic_);
  this->get_parameter("cmd_spin_topic", cmd_spin_topic_);
  this->get_parameter("input_cmd_vel_topic", input_cmd_vel_topic_);
  this->get_parameter("output_cmd_vel_topic", output_cmd_vel_topic_);
  this->get_parameter("init_spin_speed", spin_speed_);
  this->get_parameter("translation_scale", translation_scale_);
  if (
    !std::isfinite(max_odom_age_) || max_odom_age_ <= 0.0 || !std::isfinite(translation_scale_) ||
    !std::isfinite(spin_speed_)) {
    throw std::invalid_argument(
      "Velocity parameters must be finite; max_odom_age must be positive");
  }

  if (declare_parameter<bool>("guard.enabled", false)) {
    GuardConfig cfg;
    cfg.radius = declare_parameter<double>("guard.radius", cfg.radius);
    cfg.margin = declare_parameter<double>("guard.margin", cfg.margin);
    cfg.braking = declare_parameter<double>("guard.braking", cfg.braking);
    cfg.reaction = declare_parameter<double>("guard.reaction", cfg.reaction);
    cfg.visibility = declare_parameter<double>("guard.visibility", cfg.visibility);
    cfg.max_age = declare_parameter<double>("guard.max_age", cfg.max_age);
    cfg.release_scans = declare_parameter<int>("guard.release_scans", cfg.release_scans);
    if (std::abs(translation_scale_) != 1.0 || input_cmd_vel_topic_ != "cmd_vel_monitored") {
      throw std::invalid_argument(
        "Guard requires monitored Twist input and unit translation scale");
    }
    guard_ = std::make_unique<BrakingGuard>(cfg);
    guard_timeout_ = cfg.max_age;
    scan_sub_ = create_subscription<sensor_msgs::msg::LaserScan>(
      "safety_scan", rclcpp::SensorDataQoS().keep_last(1),
      std::bind(&FakeVelTransform::scanCallback, this, std::placeholders::_1));
    guard_timer_ = create_wall_timer(
      std::chrono::milliseconds(20), std::bind(&FakeVelTransform::watchInputs, this));
    RCLCPP_INFO(
      get_logger(), "Braking guard enabled, ceiling %.3f m/s", guard_->limit(cfg.visibility));
  }

  tf_broadcaster_ = std::make_unique<tf2_ros::TransformBroadcaster>(*this);

  cmd_vel_chassis_pub_ =
    this->create_publisher<geometry_msgs::msg::TwistStamped>(output_cmd_vel_topic_, 1);

  if (declare_parameter<bool>("publish_navigation_heading", true)) {
    heading_pub_ = create_publisher<geometry_msgs::msg::PoseStamped>("~/navigation_heading", 1);
    heading_timer_ = rclcpp::create_timer(
      this, get_clock(), rclcpp::Duration::from_seconds(0.01),
      std::bind(&FakeVelTransform::publishHeading, this));
  }

  cmd_spin_sub_ = this->create_subscription<example_interfaces::msg::Float32>(
    cmd_spin_topic_, 1, std::bind(&FakeVelTransform::cmdSpinCallback, this, std::placeholders::_1));
  cmd_vel_sub_ = this->create_subscription<geometry_msgs::msg::Twist>(
    input_cmd_vel_topic_, 1,
    std::bind(&FakeVelTransform::cmdVelCallback, this, std::placeholders::_1));

  odom_sub_ = this->create_subscription<nav_msgs::msg::Odometry>(
    odom_topic_, rclcpp::SensorDataQoS().keep_last(1),
    std::bind(&FakeVelTransform::odometryCallback, this, std::placeholders::_1));
}

void FakeVelTransform::cmdSpinCallback(const example_interfaces::msg::Float32::SharedPtr msg)
{
  spin_speed_ = std::isfinite(msg->data) ? msg->data : 0.0f;
}

void FakeVelTransform::odometryCallback(const nav_msgs::msg::Odometry::ConstSharedPtr & msg)
{
  const auto & q = msg->pose.pose.orientation;
  const double norm = q.x * q.x + q.y * q.y + q.z * q.z + q.w * q.w;
  const auto stamp = rclcpp::Time(msg->header.stamp);
  const double age = (now() - stamp).seconds();
  if (
    stamp.nanoseconds() <= 0 ||
    (yaw_prediction_horizon_ > 0.0 &&
      (msg->header.frame_id != "odom" || !std::isfinite(msg->twist.twist.angular.z))) ||
    msg->child_frame_id != robot_base_frame_ || !std::isfinite(norm) ||
    std::abs(norm - 1.0) > 0.01 || age < -0.05 || age > max_odom_age_) {
    heading_.reset();
    odom_ready_ = false;
    if (guard_) {
      guard_->invalidate();
    }
    return;
  }
  if (odom_ready_ && stamp < odom_stamp_) {
    if (guard_) {
      guard_->invalidate();
    }
    return;
  }
  current_robot_base_angle_ = tf2::getYaw(q);
  measured_yaw_rate_ = msg->twist.twist.angular.z;
  if (guard_) {
    const auto & v = msg->twist.twist.linear;
    const double c = std::cos(current_robot_base_angle_);
    const double s = std::sin(current_robot_base_angle_);
    velocity_ = {c * v.x - s * v.y, s * v.x + c * v.y};
    if (msg->header.frame_id != "odom" || !std::isfinite(velocity_.speed())) {
      heading_.reset();
      odom_ready_ = false;
      guard_->invalidate();
      return;
    }
    if (age < 0.0 || age > guard_timeout_) {
      RCLCPP_WARN_THROTTLE(
        get_logger(), *get_clock(), 2000,
        "Braking guard rejected odometry age=%.3fs (limit=%.3fs)", age, guard_timeout_);
      heading_.reset();
      guard_->invalidate();
      odom_ready_ = false;
      return;
    }
    guard_->observeOdometry(velocity_, stamp.nanoseconds());
  }
  odom_stamp_ = stamp;
  odom_ready_ = true;
  publishTransform();

  if (heading_pub_) {
    const auto & p = msg->pose.pose.position;
    if (
      msg->header.frame_id.empty() || !std::isfinite(p.x) || !std::isfinite(p.y) ||
      !std::isfinite(p.z)) {
      heading_.reset();
      return;
    }
    if (preview_.header.frame_id != msg->header.frame_id) {
      heading_.reset();
    }
    preview_.header.frame_id = msg->header.frame_id;
    preview_.pose.position = p;
    heading_.observe(now().nanoseconds(), stamp.nanoseconds(), current_robot_base_angle_);
  }
}

void FakeVelTransform::scanCallback(const sensor_msgs::msg::LaserScan::ConstSharedPtr msg)
{
  obstacle_points_.clear();
  scan_stamp_ = msg->header.stamp;
  if (
    msg->header.frame_id != fake_robot_base_frame_ || !std::isfinite(msg->angle_min) ||
    !std::isfinite(msg->angle_increment) ||
    !(msg->angle_increment > 0.0 && msg->angle_increment < 0.02) ||
    std::abs(msg->angle_increment * msg->ranges.size() - 2.0 * M_PI) > 0.02 ||
    !guard_->coversRange(msg->range_min, msg->range_max)) {
    RCLCPP_WARN_THROTTLE(
      get_logger(), *get_clock(), 2000,
      "Braking guard rejected safety_scan: frame=%s (want %s) n=%zu inc=%.5f r=[%.2f,%.2f]",
      msg->header.frame_id.c_str(), fake_robot_base_frame_.c_str(), msg->ranges.size(),
      msg->angle_increment, msg->range_min, msg->range_max);
    guard_->invalidate();
    return;
  }
  for (size_t i = 0; i < msg->ranges.size(); ++i) {
    const double r = msg->ranges[i];
    if (!std::isfinite(r) || r < msg->range_min || r > msg->range_max) {
      continue;
    }
    const double a = msg->angle_min + i * static_cast<double>(msg->angle_increment);
    obstacle_points_.push_back({r * std::cos(a), r * std::sin(a)});
  }
}

void FakeVelTransform::publishStop()
{
  heading_.reset();
  geometry_msgs::msg::TwistStamped stop;
  stop.header.stamp = now();
  stop.header.frame_id = robot_base_frame_;
  cmd_vel_chassis_pub_->publish(stop);
  moving_ = false;
}

void FakeVelTransform::watchInputs()
{
  if (!moving_) {
    return;
  }
  const auto stamp = now();
  const double scan_age = (stamp - scan_stamp_).seconds();
  const double odom_age = (stamp - odom_stamp_).seconds();
  const std::chrono::duration<double> elapsed = std::chrono::steady_clock::now() - last_command_;
  if (
    !odom_ready_ || obstacle_points_.empty() || elapsed.count() > guard_timeout_ || scan_age < 0 ||
    scan_age > guard_timeout_ || odom_age < 0 || odom_age > guard_timeout_) {
    guard_->invalidate();
    publishStop();
    RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 2000, "Guard input timed out");
  }
}

void FakeVelTransform::cmdVelCallback(const geometry_msgs::msg::Twist::SharedPtr msg)
{
  const auto stamp = now();
  const double age = (stamp - odom_stamp_).seconds();
  if (
    !odom_ready_ || age < -0.05 || age > max_odom_age_ || !std::isfinite(msg->linear.x) ||
    !std::isfinite(msg->linear.y) || !std::isfinite(msg->angular.z)) {
    if (guard_) {
      guard_->invalidate();
    }
    publishStop();
    RCLCPP_WARN_THROTTLE(
      get_logger(), *get_clock(), 2000, "Waiting for fresh odometry and finite velocity input");
    return;
  }

  double scale = 1.0;
  if (guard_) {
    last_command_ = std::chrono::steady_clock::now();
    scale = guard_->scale(
      {msg->linear.x, msg->linear.y}, velocity_, obstacle_points_, scan_stamp_.nanoseconds(),
      (stamp - scan_stamp_).seconds(), age);
    // Never add the independent spin request back to a monitor stop.
    const bool nonzero_req =
      (std::hypot(msg->linear.x, msg->linear.y) > 1e-4 || std::abs(msg->angular.z) > 1e-4);
    if (scale <= 0.0 || !nonzero_req) {
      if (scale <= 0.0 && nonzero_req) {
        RCLCPP_WARN_THROTTLE(
          get_logger(), *get_clock(), 1000,
          "Braking guard holding stop: reason=%s held=%d stationary=%d clear=%d speed=%.3f "
          "req=(%.2f,%.2f) pts=%zu scan_age=%.3f odom_age=%.3f",
          guard_->lastRejectReason(), guard_->isHeld() ? 1 : 0, guard_->isStationary() ? 1 : 0,
          guard_->clearScans(), velocity_.speed(), msg->linear.x, msg->linear.y,
          obstacle_points_.size(), (stamp - scan_stamp_).seconds(), age);
      }
      publishStop();
      return;
    }
    moving_ = true;
  }
  const double delta = yaw_prediction_horizon_ > 0.0
    ? measured_yaw_rate_ * std::min(yaw_prediction_horizon_, std::max(0.0, age))
    : 0.0;
  // Bound the correction even for a finite but implausible rate (0.45 rad in 150 ms).
  auto output = transformVelocity(
    msg, static_cast<float>(current_robot_base_angle_ + std::clamp(delta, -0.45, 0.45)));
  output.twist.linear.x *= scale;
  output.twist.linear.y *= scale;
  cmd_vel_chassis_pub_->publish(output);
  if (heading_pub_) {
    heading_.command(
      rclcpp::Time(output.header.stamp).nanoseconds(),
      msg->linear.x * scale, msg->linear.y * scale);
  }
}

void FakeVelTransform::publishHeading()
{
  const auto stamp = now();
  double yaw;
  if (!heading_.sample(stamp.nanoseconds(), yaw)) {
    return;
  }
  preview_.header.stamp = stamp;
  tf2::Quaternion q;
  q.setRPY(0., 0., yaw);
  preview_.pose.orientation = tf2::toMsg(q);
  heading_pub_->publish(preview_);
}

void FakeVelTransform::publishTransform()
{
  geometry_msgs::msg::TransformStamped t;
  t.header.stamp = odom_stamp_;
  t.header.frame_id = robot_base_frame_;
  t.child_frame_id = fake_robot_base_frame_;
  tf2::Quaternion q;
  q.setRPY(0, 0, -current_robot_base_angle_);
  t.transform.rotation = tf2::toMsg(q);
  tf_broadcaster_->sendTransform(t);
}

geometry_msgs::msg::TwistStamped FakeVelTransform::transformVelocity(
  const geometry_msgs::msg::Twist::SharedPtr & twist, float yaw_diff)
{
  geometry_msgs::msg::TwistStamped aft_tf_vel;
  aft_tf_vel.header.stamp = this->get_clock()->now();
  aft_tf_vel.header.frame_id = robot_base_frame_;
  aft_tf_vel.twist.angular.z = twist->angular.z + spin_speed_;
  // Adapt the hardware velocity interface once; simulation keeps the standard sign.
  aft_tf_vel.twist.linear.x =
    translation_scale_ * (twist->linear.x * cos(yaw_diff) + twist->linear.y * sin(yaw_diff));
  aft_tf_vel.twist.linear.y =
    translation_scale_ * (-twist->linear.x * sin(yaw_diff) + twist->linear.y * cos(yaw_diff));
  return aft_tf_vel;
}

}  // namespace fake_vel_transform

#include "rclcpp_components/register_node_macro.hpp"
RCLCPP_COMPONENTS_REGISTER_NODE(fake_vel_transform::FakeVelTransform)

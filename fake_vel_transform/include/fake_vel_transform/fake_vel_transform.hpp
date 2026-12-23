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

#ifndef FAKE_VEL_TRANSFORM__FAKE_VEL_TRANSFORM_HPP_
#define FAKE_VEL_TRANSFORM__FAKE_VEL_TRANSFORM_HPP_

#include <chrono>
#include <memory>
#include <string>
#include <vector>

#include "example_interfaces/msg/float32.hpp"
#include "fake_vel_transform/braking_guard.hpp"
#include "fake_vel_transform/navigation_heading.hpp"
#include "geometry_msgs/msg/pose_stamped.hpp"
#include "geometry_msgs/msg/twist.hpp"
#include "geometry_msgs/msg/twist_stamped.hpp"
#include "nav_msgs/msg/odometry.hpp"
#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/laser_scan.hpp"
#include "tf2_ros/transform_broadcaster.h"

namespace fake_vel_transform
{
class FakeVelTransform : public rclcpp::Node
{
public:
  explicit FakeVelTransform(const rclcpp::NodeOptions & options);

private:
  void odometryCallback(const nav_msgs::msg::Odometry::ConstSharedPtr & msg);
  void cmdVelCallback(const geometry_msgs::msg::Twist::SharedPtr msg);
  void cmdSpinCallback(example_interfaces::msg::Float32::SharedPtr msg);
  void scanCallback(const sensor_msgs::msg::LaserScan::ConstSharedPtr msg);
  void publishStop();
  void watchInputs();
  void publishTransform();
  void publishHeading();
  geometry_msgs::msg::TwistStamped transformVelocity(
    const geometry_msgs::msg::Twist::SharedPtr & twist, float yaw_diff);

  rclcpp::Subscription<geometry_msgs::msg::Twist>::SharedPtr cmd_vel_sub_;
  rclcpp::Subscription<example_interfaces::msg::Float32>::SharedPtr cmd_spin_sub_;
  rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr odom_sub_;
  rclcpp::Subscription<sensor_msgs::msg::LaserScan>::SharedPtr scan_sub_;

  rclcpp::Publisher<geometry_msgs::msg::TwistStamped>::SharedPtr cmd_vel_chassis_pub_;

  NavigationHeading heading_;
  geometry_msgs::msg::PoseStamped preview_;
  rclcpp::Publisher<geometry_msgs::msg::PoseStamped>::SharedPtr heading_pub_;
  rclcpp::TimerBase::SharedPtr heading_timer_;

  std::unique_ptr<BrakingGuard> guard_;
  rclcpp::TimerBase::SharedPtr guard_timer_;
  std::vector<XY> obstacle_points_;
  XY velocity_{0, 0};
  rclcpp::Time scan_stamp_{0, 0, RCL_ROS_TIME};
  std::chrono::steady_clock::time_point last_command_{};
  bool moving_{false};
  double guard_timeout_{0.0};

  std::unique_ptr<tf2_ros::TransformBroadcaster> tf_broadcaster_;

  std::string robot_base_frame_;
  std::string fake_robot_base_frame_;
  std::string odom_topic_;
  std::string cmd_spin_topic_;
  std::string input_cmd_vel_topic_;
  std::string output_cmd_vel_topic_;
  float spin_speed_;
  double translation_scale_{1.0};
  double max_odom_age_{0.5};
  double yaw_prediction_horizon_{0.0};
  double measured_yaw_rate_{0.0};

  double current_robot_base_angle_{0.0};
  rclcpp::Time odom_stamp_{0, 0, RCL_ROS_TIME};
  bool odom_ready_{false};
};

}  // namespace fake_vel_transform

#endif  // FAKE_VEL_TRANSFORM__FAKE_VEL_TRANSFORM_HPP_

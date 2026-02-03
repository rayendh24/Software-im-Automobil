// Copyright 2025 Phoenix Racing Team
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

#ifndef AUNA_PHYSICAL_CAR__VESC_START_HPP_
#define AUNA_PHYSICAL_CAR__VESC_START_HPP_

#include "ackermann_msgs/msg/ackermann_drive_stamped.hpp"
#include "geometry_msgs/msg/twist.hpp"
#include "nav_msgs/msg/odometry.hpp"
#include "rclcpp/rclcpp.hpp"

class VescStart : public rclcpp::Node
{
public:
  VescStart();

private:
  rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr odometry_subscription;
  rclcpp::Publisher<ackermann_msgs::msg::AckermannDriveStamped>::SharedPtr
    cmd_vel_ackermann_publisher;
  rclcpp::TimerBase::SharedPtr timer;

  void timer_callback();
  void odometry_callback(const nav_msgs::msg::Odometry::SharedPtr msg);
};

#endif  // AUNA_PHYSICAL_CAR__VESC_START_HPP_

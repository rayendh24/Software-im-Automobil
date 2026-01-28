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

#include "auna_physical_car/vesc_start.hpp"


VescStart::VescStart()
: Node("vesc_start")
{
  odometry_subscription = this->create_subscription<nav_msgs::msg::Odometry>("odom", 2,
      [this](const nav_msgs::msg::Odometry::SharedPtr msg){odometry_callback(msg);});
  cmd_vel_ackermann_publisher =
    this->create_publisher<ackermann_msgs::msg::AckermannDriveStamped>("cmd_vel_ackermann", 2);
  timer = this->create_wall_timer(std::chrono::milliseconds(100),
    std::bind(&VescStart::timer_callback, this));
}

// Publish cmd_vel_ackermann to start the vesc
void VescStart::timer_callback()
{
  ackermann_msgs::msg::AckermannDriveStamped cmd_vel_ackermann_msg;

  cmd_vel_ackermann_msg.header.stamp = this->get_clock()->now();
  cmd_vel_ackermann_msg.header.frame_id = "base_link";
  cmd_vel_ackermann_msg.drive.speed = 0.0;
  cmd_vel_ackermann_msg.drive.steering_angle = 0.0;

  cmd_vel_ackermann_publisher->publish(cmd_vel_ackermann_msg);
}

// Subscribe to odom to start the vesc
void VescStart::odometry_callback(const nav_msgs::msg::Odometry::SharedPtr msg)
{
  (void)msg;
  RCLCPP_INFO(this->get_logger(), "Vesc started");
  timer->cancel();
  rclcpp::shutdown();
}

#include <chrono>
#include <cstdlib>
#include <functional>
#include <memory>
#include <nav_msgs/msg/detail/odometry__struct.hpp>
#include <sensor_msgs/msg/detail/imu__struct.hpp>
#include <sensor_msgs/msg/detail/laser_scan__struct.hpp>
#include <string>

#include "rclcpp/rclcpp.hpp"
#include "std_msgs/msg/string.hpp"
#include "sensor_msgs/msg/laser_scan.hpp"
#include "nav_msgs/msg/odometry.hpp"
#include "std_srvs/srv/set_bool.hpp"

using namespace std::chrono_literals;
using std::placeholders::_1;

class AutomaticEmergencyBrake : public rclcpp::Node{
public:
  AutomaticEmergencyBrake()
  : Node("automatic_Emergency_Brake")
  {
    subscription1 = this->create_subscription<sensor_msgs::msg::LaserScan>(
      "/robot2/scan", 10, std::bind(&AutomaticEmergencyBrake::scan_callback, this, _1));

    subscription2 = this->create_subscription<nav_msgs::msg::Odometry>(
      "/robot1/odom", 10, std::bind(&AutomaticEmergencyBrake::odom_callback, this, _1));
      
    emergency_client_ = this->create_client<std_srvs::srv::SetBool>("/trigger_emergency_stop");

    timer_ = this->create_wall_timer(
      1ms, std::bind(&AutomaticEmergencyBrake::ttc, this));

    RCLCPP_INFO(this->get_logger(), "Automatic Emergency Brake started.");
  }


  private:
  double min_distance_ = std::numeric_limits<double>::infinity();
  double velocity_ = 0.0;
  const double ttc_threshold_ = 1.0;

  void scan_callback(const sensor_msgs::msg::LaserScan & msg) 
  {
    min_distance_ = std::numeric_limits<double>::infinity();
    for (auto r : msg.ranges)
    {
      if (std::isfinite(r) && r < min_distance_)
        min_distance_ = r;
    }
  }

  void odom_callback(const nav_msgs::msg::Odometry & msg)
  {
     velocity_ = std::sqrt(
      std::pow(msg.twist.twist.linear.x, 2) +
      std::pow(msg.twist.twist.linear.y, 2));
  }

  void ttc(){
    if (velocity_ <= 0.01) return; 
    if (!std::isfinite(min_distance_)) return;  

    double ttc = min_distance_ / velocity_;

    RCLCPP_DEBUG(this->get_logger(),
      "min_distance=%.2f m, velocity=%.2f m/s, TTC=%.2f s",
      min_distance_, velocity_, ttc);

    if (ttc < ttc_threshold_)
    {
      RCLCPP_WARN(this->get_logger(),
        "TTC (%.2f s) below threshold (%.2f)! Triggering emergency stop.",
        ttc, ttc_threshold_);
      send_emergency_stop(true);
    }
  } 

  void send_emergency_stop(bool stop)
  {
    if (!emergency_client_->wait_for_service(100ms))
    {
      RCLCPP_ERROR(this->get_logger(), "Emergency stop service not available!");
      return;
    }

    auto req = std::make_shared<std_srvs::srv::SetBool::Request>();
    req->data = stop;

    auto future = emergency_client_->async_send_request(req);
  }
  rclcpp::Subscription<sensor_msgs::msg::LaserScan>::SharedPtr subscription1;
  rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr subscription2;
  rclcpp::Client<std_srvs::srv::SetBool>::SharedPtr emergency_client_;
  rclcpp::TimerBase::SharedPtr timer_;
}
;



int main(int argc, char * argv[])
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<AutomaticEmergencyBrake>());
  rclcpp::shutdown();
  return 0;
}
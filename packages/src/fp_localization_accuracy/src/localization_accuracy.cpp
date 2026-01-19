#include <cmath>
#include <memory>
#include <string>
#include <algorithm>

#include "rclcpp/rclcpp.hpp"
#include "std_msgs/msg/float32.hpp"

#include "tf2/LinearMath/Quaternion.h"
#include "tf2/utils.h"
#include "tf2_ros/buffer.h"
#include "tf2_ros/transform_listener.h"
#include "geometry_msgs/msg/transform_stamped.hpp"

class LocalizationAccuracyNode : public rclcpp::Node
{
public:
  LocalizationAccuracyNode()
  : Node("localization_accuracy")
  {
    // Frames + rate
    map_frame_ = this->declare_parameter<std::string>("map_frame", "map");
    gt_frame_  = this->declare_parameter<std::string>("gt_frame",  "robot1/ground_truth_base_link");
    est_frame_ = this->declare_parameter<std::string>("est_frame", "robot1/base_link");
    rate_hz_   = this->declare_parameter<double>("rate_hz", 10.0);

    bool use_sim_time = false;
    this->get_parameter_or("use_sim_time", use_sim_time, false);

    // TF
    tf_buffer_   = std::make_unique<tf2_ros::Buffer>(this->get_clock());
    tf_listener_ = std::make_shared<tf2_ros::TransformListener>(*tf_buffer_);

    // Publishers
    pos_pub_ = this->create_publisher<std_msgs::msg::Float32>(
      "/robot1/localization_accuracy/position_error", rclcpp::QoS(10));

    yaw_pub_ = this->create_publisher<std_msgs::msg::Float32>(
      "/robot1/localization_accuracy/orientation_error", rclcpp::QoS(10));

    // Timer
    const auto period_ms = std::chrono::milliseconds(
      static_cast<int>(std::round(1000.0 / std::max(0.1, rate_hz_))));
    timer_ = this->create_wall_timer(period_ms, std::bind(&LocalizationAccuracyNode::onTimer, this));

    RCLCPP_INFO(this->get_logger(),
      "LocalizationAccuracyNode started. use_sim_time=%s, rate=%.1f Hz",
      use_sim_time ? "true" : "false", rate_hz_);

    RCLCPP_INFO(this->get_logger(),
      "Comparing in frame '%s': GT=%s, EST=%s",
      map_frame_.c_str(), gt_frame_.c_str(), est_frame_.c_str());
  }

private:
  static double wrapToPi(double a)
  {
    while (a > M_PI) a -= 2.0 * M_PI;
    while (a < -M_PI) a += 2.0 * M_PI;
    return a;
  }

  static double shortestAngularDistance(double a, double b)
  {
    return wrapToPi(a - b);
  }

  void onTimer()
  {
    try {
      // 1) Get latest for both
      auto tf_gt_latest  = tf_buffer_->lookupTransform(map_frame_, gt_frame_,  tf2::TimePointZero);
      auto tf_est_latest = tf_buffer_->lookupTransform(map_frame_, est_frame_, tf2::TimePointZero);

      // 2) Common timestamp = earlier stamp (exists in both histories)
      rclcpp::Time t_gt(tf_gt_latest.header.stamp);
      rclcpp::Time t_est(tf_est_latest.header.stamp);
      rclcpp::Time t_common = (t_gt < t_est) ? t_gt : t_est;

      // 3) Re-query both at the same time
      auto tf_gt  = tf_buffer_->lookupTransform(map_frame_, gt_frame_,  t_common);
      auto tf_est = tf_buffer_->lookupTransform(map_frame_, est_frame_, t_common);

      // Position error (XY only)
      const double dx = tf_gt.transform.translation.x - tf_est.transform.translation.x;
      const double dy = tf_gt.transform.translation.y - tf_est.transform.translation.y;
      const double pos_err = std::sqrt(dx * dx + dy * dy);

      // Yaw error (radians, absolute)
      tf2::Quaternion qg(
        tf_gt.transform.rotation.x,
        tf_gt.transform.rotation.y,
        tf_gt.transform.rotation.z,
        tf_gt.transform.rotation.w);

      tf2::Quaternion qe(
        tf_est.transform.rotation.x,
        tf_est.transform.rotation.y,
        tf_est.transform.rotation.z,
        tf_est.transform.rotation.w);

      const double gyaw = tf2::getYaw(qg);
      const double lyaw = tf2::getYaw(qe);
      const double yaw_err_rad = std::fabs(shortestAngularDistance(gyaw, lyaw));

      // Publish
      std_msgs::msg::Float32 pos_msg;
      pos_msg.data = static_cast<float>(pos_err);
      pos_pub_->publish(pos_msg);

      std_msgs::msg::Float32 yaw_msg;
      yaw_msg.data = static_cast<float>(yaw_err_rad);
      yaw_pub_->publish(yaw_msg);

    } catch (const tf2::TransformException & e) {
      RCLCPP_WARN_THROTTLE(this->get_logger(), *this->get_clock(), 2000,
        "TF lookup failed: %s", e.what());
      return;
    }
  }

  std::string map_frame_;
  std::string gt_frame_;
  std::string est_frame_;
  double rate_hz_;

  std::unique_ptr<tf2_ros::Buffer> tf_buffer_;
  std::shared_ptr<tf2_ros::TransformListener> tf_listener_;

  rclcpp::Publisher<std_msgs::msg::Float32>::SharedPtr pos_pub_;
  rclcpp::Publisher<std_msgs::msg::Float32>::SharedPtr yaw_pub_;
  rclcpp::TimerBase::SharedPtr timer_;
};

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<LocalizationAccuracyNode>());
  rclcpp::shutdown();
  return 0;
}

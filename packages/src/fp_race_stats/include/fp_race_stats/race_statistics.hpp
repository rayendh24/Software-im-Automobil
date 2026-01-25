#ifndef FP_RACE_STATS__RACE_STATISTICS_HPP_
#define FP_RACE_STATS__RACE_STATISTICS_HPP_

#include <deque>
#include <string>
#include <vector>

#include "geometry_msgs/msg/pose_stamped.hpp"
#include "nav_msgs/msg/odometry.hpp"
#include "rclcpp/rclcpp.hpp"

class RaceStatistics : public rclcpp::Node
{
public:
  RaceStatistics();

private:
  // ===== Params =====
  std::string odom_topic_;
  std::string pose_topic_;

  double print_period_s_{0.5};

  // Finish line segment endpoints (map/world coordinates)
  // crossing_direction_ = +1 means "cross from negative side to positive side"
  // crossing_direction_ = -1 flips it
  std::vector<double> finish_p1_{0.0, 0.0};
  std::vector<double> finish_p2_{1.0, 0.0};
  int crossing_direction_{+1};

  double min_lap_time_s_{5.0};          // ignore tiny “laps”
  double crossing_cooldown_s_{2.0};     // debounce finish line

  // ===== Subscriptions / Timer =====
  rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr odom_sub_;
  rclcpp::Subscription<geometry_msgs::msg::PoseStamped>::SharedPtr pose_sub_;
  rclcpp::TimerBase::SharedPtr print_timer_;

  // ===== Live state =====
  bool have_odom_{false};
  double current_speed_mps_{0.0};

  bool have_pose_{false};
  geometry_msgs::msg::PoseStamped prev_pose_;
  rclcpp::Time prev_pose_time_;

  // ===== Lap state =====
  bool timing_started_{false};
  int completed_laps_{0};

  rclcpp::Time lap_start_time_;
  rclcpp::Time last_crossing_time_;

  double lap_distance_m_{0.0};
  double total_distance_m_{0.0};

  std::deque<double> lap_times_s_;
  std::deque<double> lap_avg_speeds_mps_;
  double best_lap_s_{0.0};

  // ===== Callbacks =====
  void on_odom(const nav_msgs::msg::Odometry::SharedPtr msg);
  void on_pose(const geometry_msgs::msg::PoseStamped::SharedPtr msg);
  void on_print_timer();

  // ===== Geometry helpers =====
  static double speed_from_odom(const nav_msgs::msg::Odometry & msg);
  static double dist2d(double ax, double ay, double bx, double by);

  // signed distance to finish line (not normalized)
  double signed_distance_to_finish(double x, double y) const;

  // Check if segment prev->curr crosses finish segment p1->p2 in the correct direction
  bool detect_finish_crossing(
    double x0, double y0,
    double x1, double y1,
    double & t_intersect) const;

  void handle_finish_crossing(const rclcpp::Time & now);
  void print_summary_line(const rclcpp::Time & now) const;
};

#endif  // FP_RACE_STATS__RACE_STATISTICS_HPP_

#include "fp_race_stats/race_statistics.hpp"

#include <algorithm>
#include <cmath>
#include <limits>

#include "rclcpp/qos.hpp"

RaceStatistics::RaceStatistics()
: Node("race_statistics")
{
  // ---- Parameters ----
  this->declare_parameter<std::string>("odom_topic", "/robot1/odom");
  this->declare_parameter<std::string>("pose_topic", "/robot1/gazebo_pose");
  this->declare_parameter<double>("print_period_s", 0.5);

  this->declare_parameter<std::vector<double>>("finish_line.p1", {0.0, 0.0});
  this->declare_parameter<std::vector<double>>("finish_line.p2", {1.0, 0.0});
  this->declare_parameter<int>("crossing_direction", +1);

  this->declare_parameter<double>("min_lap_time_s", 5.0);
  this->declare_parameter<double>("crossing_cooldown_s", 2.0);

  this->get_parameter("odom_topic", odom_topic_);
  this->get_parameter("pose_topic", pose_topic_);
  this->get_parameter("print_period_s", print_period_s_);

  this->get_parameter("finish_line.p1", finish_p1_);
  this->get_parameter("finish_line.p2", finish_p2_);
  this->get_parameter("crossing_direction", crossing_direction_);

  this->get_parameter("min_lap_time_s", min_lap_time_s_);
  this->get_parameter("crossing_cooldown_s", crossing_cooldown_s_);

  if (finish_p1_.size() != 2 || finish_p2_.size() != 2) {
    RCLCPP_FATAL(this->get_logger(), "finish_line.p1 and p2 must be [x,y]");
    throw std::runtime_error("Bad finish line parameters");
  }
  if (crossing_direction_ != 1 && crossing_direction_ != -1) {
    RCLCPP_WARN(this->get_logger(), "crossing_direction must be +1 or -1. Forcing +1.");
    crossing_direction_ = 1;
  }

  RCLCPP_INFO(this->get_logger(), "odom_topic: %s", odom_topic_.c_str());
  RCLCPP_INFO(this->get_logger(), "pose_topic: %s", pose_topic_.c_str());
  RCLCPP_INFO(this->get_logger(), "finish p1=(%.3f, %.3f) p2=(%.3f, %.3f) dir=%d",
    finish_p1_[0], finish_p1_[1], finish_p2_[0], finish_p2_[1], crossing_direction_);
  RCLCPP_INFO(this->get_logger(), "min_lap_time_s=%.2f cooldown_s=%.2f",
    min_lap_time_s_, crossing_cooldown_s_);

  // ---- Subs ----
  auto qos = rclcpp::SensorDataQoS();

  odom_sub_ = this->create_subscription<nav_msgs::msg::Odometry>(
    odom_topic_, qos,
    [this](const nav_msgs::msg::Odometry::SharedPtr msg) { on_odom(msg); });

  pose_sub_ = this->create_subscription<geometry_msgs::msg::PoseStamped>(
    pose_topic_, qos,
    [this](const geometry_msgs::msg::PoseStamped::SharedPtr msg) { on_pose(msg); });

  // ---- Print timer ----
  print_timer_ = this->create_wall_timer(
    std::chrono::duration<double>(print_period_s_),
    [this]() { on_print_timer(); });

  last_crossing_time_ = this->now();
}

double RaceStatistics::speed_from_odom(const nav_msgs::msg::Odometry & msg)
{
  const auto & v = msg.twist.twist.linear;
  return std::sqrt(v.x * v.x + v.y * v.y + v.z * v.z);
}

double RaceStatistics::dist2d(double ax, double ay, double bx, double by)
{
  const double dx = bx - ax;
  const double dy = by - ay;
  return std::sqrt(dx * dx + dy * dy);
}

void RaceStatistics::on_odom(const nav_msgs::msg::Odometry::SharedPtr msg)
{
  current_speed_mps_ = speed_from_odom(*msg);
  have_odom_ = true;
}

double RaceStatistics::signed_distance_to_finish(double x, double y) const
{
  // Finish line direction s = p2 - p1
  const double x1 = finish_p1_[0];
  const double y1 = finish_p1_[1];
  const double x2 = finish_p2_[0];
  const double y2 = finish_p2_[1];

  const double sx = x2 - x1;
  const double sy = y2 - y1;

  // Normal n = (sy, -sx)
  const double nx = sy;
  const double ny = -sx;

  // Signed distance (not normalized) from point to infinite line through p1->p2:
  // d = (p - p1) dot n
  return (x - x1) * nx + (y - y1) * ny;
}

bool RaceStatistics::detect_finish_crossing(
  double x0, double y0,
  double x1, double y1,
  double & t_intersect) const
{
  // Line segment L: p = p1 + u*s, u in [0,1]
  const double lx1 = finish_p1_[0];
  const double ly1 = finish_p1_[1];
  const double lx2 = finish_p2_[0];
  const double ly2 = finish_p2_[1];

  const double sx = lx2 - lx1;
  const double sy = ly2 - ly1;

  // Normal n = (sy, -sx)
  const double nx = sy;
  const double ny = -sx;

  // Signed distances
  const double d0 = (x0 - lx1) * nx + (y0 - ly1) * ny;
  const double d1 = (x1 - lx1) * nx + (y1 - ly1) * ny;

  // Check sign change in desired direction
  // crossing_direction_ = +1: must go from negative -> non-negative
  // crossing_direction_ = -1: must go from positive -> non-positive
  bool crosses = false;
  if (crossing_direction_ == +1) {
    crosses = (d0 < 0.0 && d1 >= 0.0);
  } else {
    crosses = (d0 > 0.0 && d1 <= 0.0);
  }
  if (!crosses) {
    return false;
  }

  // Motion direction check: (delta dot normal) must be positive in desired direction
  const double dx = x1 - x0;
  const double dy = y1 - y0;
  const double motion_dot_n = dx * nx + dy * ny;
  if (crossing_direction_ == +1 && motion_dot_n <= 0.0) {
    return false;
  }
  if (crossing_direction_ == -1 && motion_dot_n >= 0.0) {
    return false;
  }

  // Compute intersection parameter t along motion segment:
  // (p0 + t*(p1-p0) - l1) dot n = 0
  const double denom = (dx * nx + dy * ny);
  if (std::abs(denom) < 1e-9) {
    return false;  // nearly parallel
  }
  const double t = ((lx1 - x0) * nx + (ly1 - y0) * ny) / denom;
  if (t < 0.0 || t > 1.0) {
    return false;
  }

  // Intersection point
  const double xi = x0 + t * dx;
  const double yi = y0 + t * dy;

  // Check intersection lies within finish line segment bounds (u in [0,1])
  const double sdot = sx * sx + sy * sy;
  if (sdot < 1e-9) {
    return false;
  }
  const double u = ((xi - lx1) * sx + (yi - ly1) * sy) / sdot;
  if (u < 0.0 || u > 1.0) {
    return false;
  }

  t_intersect = t;
  return true;
}

void RaceStatistics::handle_finish_crossing(const rclcpp::Time & now)
{
  // Debounce
  const double since_last = (now - last_crossing_time_).seconds();
  if (since_last < crossing_cooldown_s_) {
    return;
  }

  if (!timing_started_) {
    // First valid crossing starts the timer, does NOT count a completed lap.
    timing_started_ = true;
    lap_start_time_ = now;
    lap_distance_m_ = 0.0;
    last_crossing_time_ = now;
    RCLCPP_WARN(this->get_logger(), "Lap timing started (next crossing will complete Lap 1).");
    return;
  }

  const double lap_time = (now - lap_start_time_).seconds();
  if (lap_time < min_lap_time_s_) {
    return;
  }

  completed_laps_++;
  last_crossing_time_ = now;

  const double avg_speed = (lap_time > 1e-6) ? (lap_distance_m_ / lap_time) : 0.0;

  lap_times_s_.push_back(lap_time);
  lap_avg_speeds_mps_.push_back(avg_speed);
  if (lap_times_s_.size() > 50) {
    lap_times_s_.pop_front();
    lap_avg_speeds_mps_.pop_front();
  }

  if (best_lap_s_ <= 0.0 || lap_time < best_lap_s_) {
    best_lap_s_ = lap_time;
  }

  RCLCPP_INFO(this->get_logger(),
    "✅ LAP %d complete | time=%.3fs | lap_dist=%.2fm | avg=%.2fm/s (%.2f km/h) | best=%.3fs",
    completed_laps_, lap_time, lap_distance_m_, avg_speed, avg_speed * 3.6, best_lap_s_);

  // Reset for next lap
  lap_start_time_ = now;
  lap_distance_m_ = 0.0;
}

void RaceStatistics::on_pose(const geometry_msgs::msg::PoseStamped::SharedPtr msg)
{
  const rclcpp::Time now = this->now();

  const double x = msg->pose.position.x;
  const double y = msg->pose.position.y;

  if (!have_pose_) {
    have_pose_ = true;
    prev_pose_ = *msg;
    prev_pose_time_ = now;
    return;
  }

  // Accumulate distance (ground truth path length)
  const double px = prev_pose_.pose.position.x;
  const double py = prev_pose_.pose.position.y;

  const double seg_len = dist2d(px, py, x, y);
  if (std::isfinite(seg_len) && seg_len < 5.0) {  // sanity clamp
    total_distance_m_ += seg_len;
    if (timing_started_) {
      lap_distance_m_ += seg_len;
    }
  }

  // Detect finish line crossing
  double t = 0.0;
  if (detect_finish_crossing(px, py, x, y, t)) {
    handle_finish_crossing(now);
  }

  prev_pose_ = *msg;
  prev_pose_time_ = now;
}

void RaceStatistics::print_summary_line(const rclcpp::Time & now) const
{
  const double cur_speed_kmh = current_speed_mps_ * 3.6;

  double cur_lap_time = 0.0;
  if (timing_started_) {
    cur_lap_time = (now - lap_start_time_).seconds();
  }

  double mean_lap = 0.0;
  if (!lap_times_s_.empty()) {
    double sum = 0.0;
    for (double t : lap_times_s_) sum += t;
    mean_lap = sum / static_cast<double>(lap_times_s_.size());
  }

  RCLCPP_INFO(this->get_logger(),
    "speed=%.2fm/s (%.2fkm/h) | laps=%d | lap_time=%.2fs | lap_dist=%.1fm | total_dist=%.1fm | mean_lap=%.2fs | best=%.2fs",
    current_speed_mps_, cur_speed_kmh,
    completed_laps_, cur_lap_time, lap_distance_m_, total_distance_m_, mean_lap, best_lap_s_);
}

void RaceStatistics::on_print_timer()
{
  const auto now = this->now();

  if (!have_odom_) {
    RCLCPP_WARN_THROTTLE(this->get_logger(), *this->get_clock(), 2000,
      "No odom yet on %s", odom_topic_.c_str());
    return;
  }
  if (!have_pose_) {
    RCLCPP_WARN_THROTTLE(this->get_logger(), *this->get_clock(), 2000,
      "No pose yet on %s", pose_topic_.c_str());
    return;
  }

  print_summary_line(now);
}

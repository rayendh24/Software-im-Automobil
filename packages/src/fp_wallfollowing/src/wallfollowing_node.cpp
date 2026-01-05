#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/laser_scan.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <geometry_msgs/msg/twist_stamped.hpp>

#include <cmath>
#include <algorithm>
#include <limits>

class WallFollower : public rclcpp::Node
{
public:
    WallFollower() : Node("wall_follower", "/robot1")
    {
        scan_sub_ = this->create_subscription<sensor_msgs::msg::LaserScan>(
            "scan",
            rclcpp::SensorDataQoS(),
            std::bind(&WallFollower::scanCallback, this, std::placeholders::_1));

        cmd_pub_ = this->create_publisher<geometry_msgs::msg::TwistStamped>(
            "cmd_vel/wallfollowing", 10);

        // Control loop at 10 ms (unchanged)
        timer_ = this->create_wall_timer(
            std::chrono::milliseconds(10),
            std::bind(&WallFollower::controlLoop, this));

        RCLCPP_INFO(this->get_logger(), "Wall Following Node Started");
    }

private:
    // Get LiDAR range at a specific angle using a small window average
    float getRange(const sensor_msgs::msg::LaserScan::SharedPtr &scan, float angle_rad)
    {
        // Center index for the desired angle
        int center = std::round((angle_rad - scan->angle_min) / scan->angle_increment);

        const int window = 2;  // use center +/- 2 beams
        float sum = 0.0f;
        int count = 0;

        for (int offset = -window; offset <= window; ++offset)
        {
            int idx = center + offset;
            if (idx < 0 || idx >= static_cast<int>(scan->ranges.size()))
                continue;

            float r = scan->ranges[idx];
            if (std::isnan(r))
                continue;

            if (std::isinf(r))
                r = 10.0f;  // treat inf as "far away"

            sum += r;
            ++count;
        }

        if (count == 0)
            return std::numeric_limits<float>::quiet_NaN();

        return sum / static_cast<float>(count);
    }

    // Lidar callback
    void scanCallback(const sensor_msgs::msg::LaserScan::SharedPtr msg)
    {
        RCLCPP_DEBUG(this->get_logger(),
             "Scan received. First range = %.2f",
             msg->ranges[0]);

        latest_scan_ = msg;
    }

    // Main control loop (runs every 10 ms)
    void controlLoop()
    {
        if (!latest_scan_)
            return;

        // Tunable parameters
        const float desired_distance = 0.6f;   // target wall distance in meters
        const float theta_deg = 50.0f;        // second beam angle
        const float lookahead = 1.5f;         // shorter lookahead → less oscillatory

        const float Kp = 0.5f;                // softer P gain
        const float Kd = 0.1f;                // small D gain on filtered error
        const float dt = 0.01f;               // 10 ms loop

        const float deg2rad = static_cast<float>(M_PI) / 180.0f;
        float theta = theta_deg * deg2rad;

        // Use averaged ranges for robustness
        float b = getRange(latest_scan_, -90.0f * deg2rad);
        float a = getRange(latest_scan_, (-90.0f + theta_deg) * deg2rad);

        if (std::isnan(a) || std::isnan(b))
        {
            RCLCPP_WARN(this->get_logger(), "Invalid LiDAR readings");
            return;
        }

        // Compute wall angle
        float alpha = std::atan2((a * std::cos(theta) - b), (a * std::sin(theta)));

        // Current distance to wall
        float Dt = b * std::cos(alpha);

        // Predict future distance
        float D_t1 = Dt + lookahead * std::sin(alpha);

        // Raw error (desired - predicted)
        float error = desired_distance - D_t1;

        // Smooth the error to remove measurement noise
        const float error_alpha = 0.2f;  // 20% new, 80% old
        filtered_error_ = error_alpha * error + (1.0f - error_alpha) * filtered_error_;

        // Derivative on filtered error
        float derivative = (filtered_error_ - prev_filtered_error_) / dt;
        prev_filtered_error_ = filtered_error_;

        // Clamp derivative to avoid rare spikes
        derivative = std::clamp(derivative, -1.0f, 1.0f);

        // PD control on filtered error
        float control = Kp * filtered_error_ + Kd * derivative;

        // ------------------ Steering shaping ------------------

        // Raw steering from controller, hard bound
        float raw_steer = std::clamp(control, -0.5f, 0.5f);

        // Low-pass filter for steering (less laggy than before)
        const float steer_alpha = 0.15f;  // 15% new, 85% previous
        float filtered_steer =
            steer_alpha * raw_steer + (1.0f - steer_alpha) * prev_steer_cmd_;

        // Rate limit: max steering change per cycle
        const float max_delta_per_cycle = 0.02f;
        float delta = filtered_steer - prev_steer_cmd_;

        if (delta > max_delta_per_cycle)
            filtered_steer = prev_steer_cmd_ + max_delta_per_cycle;
        else if (delta < -max_delta_per_cycle)
            filtered_steer = prev_steer_cmd_ - max_delta_per_cycle;

        // Final steering command
        float steer = filtered_steer;
        prev_steer_cmd_ = steer;

        // Deadband to ignore tiny wiggles
        if (std::abs(steer) < 0.02f)
            steer = 0.0f;

        // ------------------ Speed logic ------------------

        float speed;
        float abs_error = std::abs(error);
        float abs_steer = std::abs(steer);

        // Optimized racing speed control
        if (abs_error < 0.04f && abs_steer < 0.10f)
            speed = 7.7f;
        else if (abs_error < 0.12f && abs_steer < 0.20f)
            speed = 5.0f;
        else if (abs_error < 0.25f && abs_steer < 0.35f)
            speed = 3.0f;
        else
            speed = 2.0f;

        // Publish TwistStamped
        geometry_msgs::msg::TwistStamped cmd;
        cmd.header.stamp = this->now();
        cmd.twist.linear.x = speed;
        cmd.twist.angular.z = steer;

        cmd_pub_->publish(cmd);

        RCLCPP_DEBUG(
           this->get_logger(),
           "cmd: v=%.2f w=%.2f | error=%.3f",
           speed, steer, error);

    }

    // Subscribers
    rclcpp::Subscription<sensor_msgs::msg::LaserScan>::SharedPtr scan_sub_;

    // Publisher
    rclcpp::Publisher<geometry_msgs::msg::TwistStamped>::SharedPtr cmd_pub_;

    // Timer
    rclcpp::TimerBase::SharedPtr timer_;

    // Latest data
    sensor_msgs::msg::LaserScan::SharedPtr latest_scan_;
    nav_msgs::msg::Odometry::SharedPtr latest_odom_;

    // Error + steering state
    float filtered_error_ = 0.0f;
    float prev_filtered_error_ = 0.0f;
    float prev_steer_cmd_ = 0.0f;
};

int main(int argc, char **argv)
{
    rclcpp::init(argc, argv);
    rclcpp::spin(std::make_shared<WallFollower>());
    rclcpp::shutdown();
    return 0;
}

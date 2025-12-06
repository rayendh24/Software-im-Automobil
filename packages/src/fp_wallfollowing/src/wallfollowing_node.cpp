#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/laser_scan.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <geometry_msgs/msg/twist_stamped.hpp>
#include <cmath>
#include <algorithm>

class WallFollower : public rclcpp::Node
{
public:
    WallFollower() : Node("wall_follower_node")

    {
    scan_sub_ = this->create_subscription<sensor_msgs::msg::LaserScan>(
    "scan", rclcpp::SensorDataQoS(),
    std::bind(&WallFollower::scanCallback, this, std::placeholders::_1));

    cmd_pub_ = this->create_publisher<geometry_msgs::msg::TwistStamped>(
    "cmd_vel/wallfollowing", 10);


    timer_ = this->create_wall_timer(
            std::chrono::milliseconds(10),
            std::bind(&WallFollower::controlLoop, this));

        RCLCPP_INFO(this->get_logger(), "Wall Following Node Started");
    }

private:

    // Get LiDAR range at a specific angle
    float getRange(const sensor_msgs::msg::LaserScan::SharedPtr &scan, float angle_rad)
    {
        int index = std::round((angle_rad - scan->angle_min) / scan->angle_increment);
        if (index < 0 || index >= static_cast<int>(scan->ranges.size()))
            return std::numeric_limits<float>::quiet_NaN();

        float r = scan->ranges[index];
        // Replaced ternary with if as you wanted
        if (std::isinf(r)) {
            return 10.0f;
         } else {
         return r;}
    }

    // Lidar callback
    void scanCallback(const sensor_msgs::msg::LaserScan::SharedPtr msg)
    {
        RCLCPP_INFO(this->get_logger(), "Scan callback triggered. First range = %.2f", msg->ranges[0]);
        latest_scan_ = msg;
    }
    // Main control loop (runs every 10 ms)
    
    void controlLoop()
    {
        if (!latest_scan_)
            return;

        // Tunable parameters
        const float desired_distance = 0.6f;   // target wall distance in meters
        const float theta_deg = 50.0;         // second beam angle
        const float lookahead = 2.0f;          // lookahead distance
        const float Kp = 1.2;                      
        const float Kd = 0.9;                 

        const float deg2rad = M_PI / 180.0;
        float theta = theta_deg * deg2rad;

        
        float b = getRange(latest_scan_, -90.0 * deg2rad);
        float a = getRange(latest_scan_, (-90.0 + theta_deg) * deg2rad);

        if (std::isnan(a) || std::isnan(b)) {
            RCLCPP_WARN(this->get_logger(), "Invalid LiDAR readings");
            return;
        }

        // Compute wall angle
        float alpha = atan2((a * cos(theta) - b), (a * sin(theta)));

        // Current distance to wall
        float Dt = b * cos(alpha);

        // Predict future distance
        float D_t1 = Dt + lookahead * sin(alpha);

        // Error (desired - predicted)
        float error = desired_distance - D_t1;

         
        // NEW PD CONTROL (replaces old P-only code)
        float derivative = (error - prev_error_) / 0.01;  
        prev_error_ = error;

        float control = Kp * error + Kd * derivative;
        // ---------------------------------------


        // Steering angle (bounded)
        float steer = std::clamp(control, -0.5f, 0.5f);

        // Speed logic based on steering angle
        float speed;

       float abs_error = std::abs(error);
       float abs_steer = std::abs(steer);

      //  NEW OPTIMIZED RACING SPEED CONTROL 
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
        RCLCPP_INFO(this->get_logger(), "Publishing cmd: speed=%.2f, steer=%.2f (error=%.2f, Dt=%.2f, a=%.2f, b=%.2f)", speed, steer, error, Dt, a, b);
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
     float prev_error_ = 0.0;   

};

int main(int argc, char **argv)
{
    rclcpp::init(argc, argv);
    rclcpp::spin(std::make_shared<WallFollower>());
    rclcpp::shutdown();
    return 0;
}


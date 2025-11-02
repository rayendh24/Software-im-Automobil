#include "rclcpp/rclcpp.hpp"
#include "std_msgs/msg/string.hpp"
#include <chrono>
#include <string>

using namespace std::chrono_literals;

// node that publishes a text message once per second
class MinimalPublisher : public rclcpp::Node
{
public:
  MinimalPublisher()
  : rclcpp::Node("minimal_publisher"), count_(0)
  {
    // create publisher on topic "chatter" with queue size 10
    publisher_ = this->create_publisher<std_msgs::msg::String>("chatter", 10);

    // call timer_callback() every 1 second
    timer_ = this->create_wall_timer(
      1000ms,
      std::bind(&MinimalPublisher::timer_callback, this));
  }

private:
  void timer_callback()
  {
    auto msg = std_msgs::msg::String();
    msg.data = "Hello from fp_minimal: " + std::to_string(count_);
    RCLCPP_INFO(this->get_logger(), "Publishing: '%s'", msg.data.c_str());
    publisher_->publish(msg);
    count_++;
  }

  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr publisher_;
  rclcpp::TimerBase::SharedPtr timer_;
  int count_;
};

int main(int argc, char * argv[])
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<MinimalPublisher>());
  rclcpp::shutdown();
  return 0;
}

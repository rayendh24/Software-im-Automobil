#include "fp_race_stats/race_statistics.hpp"

int main(int argc, char * argv[])
{
  rclcpp::init(argc, argv);
  auto node = std::make_shared<RaceStatistics>();
  rclcpp::spin(node);
  rclcpp::shutdown();
  return 0;
}

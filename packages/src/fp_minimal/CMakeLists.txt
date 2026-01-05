cmake_minimum_required(VERSION 3.8)
project(fp_minimal)

# find required packages
find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(std_msgs REQUIRED)

# build the talker node
add_executable(talker src/talker.cpp)
ament_target_dependencies(talker rclcpp std_msgs)

# build the listener node
add_executable(listener src/listener.cpp)
ament_target_dependencies(listener rclcpp std_msgs)

# install targets so ros2 run can find them
install(TARGETS
  talker
  listener
  DESTINATION lib/${PROJECT_NAME})

ament_package()


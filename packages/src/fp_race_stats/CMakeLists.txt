cmake_minimum_required(VERSION 3.8)
project(fp_race_stats)

if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 17)
endif()

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(ament_cmake_python REQUIRED)
find_package(rclcpp REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)

include_directories(include)

add_library(race_statistics_lib SHARED
  src/race_statistics/race_statistics.cpp
)

target_include_directories(race_statistics_lib PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
)


add_executable(race_statistics_node
  src/race_statistics/race_statistics_main.cpp
)

ament_target_dependencies(race_statistics_lib
  rclcpp nav_msgs geometry_msgs
)

target_link_libraries(race_statistics_node race_statistics_lib)

install(DIRECTORY launch
  DESTINATION share/${PROJECT_NAME}
)

install(TARGETS race_statistics_node
  DESTINATION lib/${PROJECT_NAME}
)

install(TARGETS race_statistics_lib
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION bin
)

ament_python_install_package(${PROJECT_NAME})

if(BUILD_TESTING)
  find_package(ament_lint_auto REQUIRED)
  ament_lint_auto_find_test_dependencies()
endif()

ament_package()

cmake_minimum_required(VERSION 3.8)
project(cpp_basic_examples)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(std_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)

add_executable(talker src/min_publisher.cpp)
ament_target_dependencies(talker rclcpp std_msgs)

add_executable(listener src/min_subscriber.cpp)
ament_target_dependencies(listener rclcpp std_msgs)

add_executable(circle_turtle src/circle_turtle.cpp)
ament_target_dependencies(circle_turtle rclcpp geometry_msgs)

install(TARGETS
  talker
  listener
  circle_turtle
  DESTINATION lib/${PROJECT_NAME})

ament_package()

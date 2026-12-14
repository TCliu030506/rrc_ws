cmake_minimum_required(VERSION 3.8)
project(force_sensor)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()
## Find catkin macros and libraries
## if COMPONENTS list like find_package(catkin REQUIRED COMPONENTS xyz)
## is used, also find other catkin packages

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(serial REQUIRED)
find_package(force_sensor_msg REQUIRED)
find_package(std_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(diagnostic_msgs REQUIRED)
find_package(yaml-cpp REQUIRED)

install(
  DIRECTORY launch
  DESTINATION share/${PROJECT_NAME}
)

install(DIRECTORY
  config
  DESTINATION share/${PROJECT_NAME}/
)

add_executable(force_sensor_node src/force_sensor.cpp)
ament_target_dependencies(force_sensor_node rclcpp std_msgs force_sensor_msg serial)
install(TARGETS force_sensor_node DESTINATION lib/${PROJECT_NAME})

add_executable(force_sensor_axis_6 src/force_sensor_axis_6.cpp)
ament_target_dependencies(force_sensor_axis_6 rclcpp geometry_msgs serial)
install(TARGETS force_sensor_axis_6 DESTINATION lib/${PROJECT_NAME})

add_executable(force_sensor_y75
  src/force_sensor_y75.cpp
  src/serial_transport.cpp
  src/zkmd_device.cpp
  src/zkmd_session.cpp)
target_include_directories(force_sensor_y75 PRIVATE include)
target_compile_features(force_sensor_y75 PRIVATE cxx_std_17)
ament_target_dependencies(force_sensor_y75 rclcpp geometry_msgs diagnostic_msgs serial)
install(TARGETS force_sensor_y75 DESTINATION lib/${PROJECT_NAME})

if(BUILD_TESTING)
  find_package(ament_lint_auto REQUIRED)
  # the following line skips the linter which checks for copyrights
  # comment the line when a copyright and license is added to all source files
  set(ament_cmake_copyright_FOUND TRUE)
  # the following line skips cpplint (only works in a git repo)
  # comment the line when this package is in a git repo and when
  # a copyright and license is added to all source files
  set(ament_cmake_cpplint_FOUND TRUE)
  ament_lint_auto_find_test_dependencies()
endif()

ament_package()


cmake_minimum_required(VERSION 3.8)
project(can_heartbeat_monitor)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

# find dependencies
find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)

# Find dependencies
find_package(rclcpp REQUIRED)

# Add executable
add_executable(can_heartbeat_monitor src/CANHeartbeatMonitor.cpp)

# Specify libraries to link a library or executable target against
ament_target_dependencies(can_heartbeat_monitor rclcpp)

# Install executables and/or libraries
install(TARGETS
  can_heartbeat_monitor
  DESTINATION lib/${PROJECT_NAME}/
)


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

cmake_minimum_required(VERSION 3.8)
project(byd_bringup_cpp)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

# find dependencies
find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(std_msgs REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(tf2_ros REQUIRED)
find_package(tf2 REQUIRED)
find_package(sensor_msgs REQUIRED)

add_executable(motor_controller src/fb_motor_controller_cpp.cpp)
add_executable(odom_publisher src/byd_odometry_publisher_cpp.cpp)
add_executable(imu_data_modifier src/imu_data_modifier.cpp)
add_executable(odot_publisher src/odot_publisher.cpp)
add_executable(fork_height_publisher src/fork_height_publisher.cpp)
add_executable(fhp_v2 src/fhp_v3.cpp)
add_executable(current_pose_recovery src/current_pose_recovery.cpp)
add_executable(last_amcl_pose src/last_amcl_pose.cpp)
add_executable(current_pose_publisher_node src/current_pose_publisher_node.cpp)
add_executable(byd_precise_controller src/byd_precise_controller.cpp)



ament_target_dependencies(imu_data_modifier rclcpp nav_msgs sensor_msgs geometry_msgs)
ament_target_dependencies(odom_publisher rclcpp std_msgs nav_msgs geometry_msgs tf2_ros)
ament_target_dependencies(odot_publisher rclcpp std_msgs nav_msgs geometry_msgs tf2_ros)
ament_target_dependencies(fork_height_publisher rclcpp std_msgs nav_msgs geometry_msgs tf2_ros)
ament_target_dependencies(fhp_v2 rclcpp std_msgs nav_msgs geometry_msgs tf2_ros)
ament_target_dependencies(motor_controller rclcpp std_msgs nav_msgs geometry_msgs tf2_ros)
ament_target_dependencies(last_amcl_pose rclcpp std_msgs nav_msgs geometry_msgs tf2_ros)
ament_target_dependencies(current_pose_recovery rclcpp geometry_msgs)
ament_target_dependencies(current_pose_publisher_node rclcpp tf2 tf2_ros geometry_msgs)
ament_target_dependencies(byd_precise_controller rclcpp tf2 tf2_ros geometry_msgs)


install(TARGETS
  motor_controller
  odom_publisher
  imu_data_modifier
  odot_publisher
  fhp_v2
  fork_height_publisher
  current_pose_recovery
  last_amcl_pose
  current_pose_publisher_node
  byd_precise_controller
  DESTINATION lib/${PROJECT_NAME})

# uncomment the following section in order to fill in
# further dependencies manually.
# find_package(<dependency> REQUIRED)

# Install launch files.
install(DIRECTORY
  launch
  DESTINATION share/${PROJECT_NAME}/
)

if(BUILD_TESTING)
  find_package(ament_lint_auto REQUIRED)
  # the following line skips the linter which checks for copyrights
  # uncomment the line when a copyright and license is not present in all source files
  #set(ament_cmake_copyright_FOUND TRUE)
  # the following line skips cpplint (only works in a git repo)
  # uncomment the line when this package is not in a git repo
  #set(ament_cmake_cpplint_FOUND TRUE)
  ament_lint_auto_find_test_dependencies()
endif()

ament_package()

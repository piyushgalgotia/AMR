cmake_minimum_required(VERSION 3.8)
project(safety_demo)

# Add compiler options for warnings
if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

# Find dependencies
find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(visualization_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(std_msgs REQUIRED)
find_package(tf2_ros REQUIRED)
find_package(tf2_geometry_msgs REQUIRED)
find_package(nav_msgs REQUIRED)

# Find SQLiteCpp
find_package(SQLiteCpp REQUIRED)

# Add executable
add_executable(safety_node src/safety_node.cpp)

# Link dependencies
ament_target_dependencies(safety_node
  rclcpp
  visualization_msgs
  geometry_msgs
  nav_msgs
  sensor_msgs
  std_msgs
  tf2_ros
  tf2_geometry_msgs
  SQLiteCpp  # Add SQLiteCpp to the dependencies
)

# Link SQLiteCpp and sqlite3 libraries directly
target_link_libraries(safety_node
  SQLiteCpp   # Link SQLiteCpp library
  sqlite3     # Link sqlite3 library
)

# Install the executable
install(TARGETS 
    safety_node
    DESTINATION lib/${PROJECT_NAME})

# Add executable
add_executable(safety_node_viz src/safety_node_viz.cpp)

# Link dependencies
ament_target_dependencies(safety_node_viz
  rclcpp
  visualization_msgs
  geometry_msgs
  nav_msgs
  sensor_msgs
  std_msgs
  tf2_ros
  tf2_geometry_msgs
  SQLiteCpp  # Add SQLiteCpp to the dependencies
)

# Link SQLiteCpp and sqlite3 libraries directly
target_link_libraries(safety_node_viz
  SQLiteCpp   # Link SQLiteCpp library
  sqlite3     # Link sqlite3 library
)

# Install the executable
install(TARGETS 
    safety_node_viz
    DESTINATION lib/${PROJECT_NAME})

# Add optional testing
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

# Finalize the ament package
ament_package()

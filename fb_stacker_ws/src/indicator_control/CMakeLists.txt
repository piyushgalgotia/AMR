cmake_minimum_required(VERSION 3.5)
project(indicator_control)

# Default to C++14
if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 14)
endif()

# Find dependencies
find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(geometry_msgs REQUIRED)

# Include SocketCAN
find_package(PkgConfig REQUIRED)
#pkg_check_modules(SOCKETCAN REQUIRED libsocketcan)

include_directories(
  include
  ${SOCKETCAN_INCLUDE_DIRS}
)

add_executable(indicator_control_node src/indicator_control.cpp)

ament_target_dependencies(indicator_control_node rclcpp geometry_msgs)

target_link_libraries(indicator_control_node ${SOCKETCAN_LIBRARIES})

install(TARGETS
  indicator_control_node
  DESTINATION lib/${PROJECT_NAME}
)

ament_package()

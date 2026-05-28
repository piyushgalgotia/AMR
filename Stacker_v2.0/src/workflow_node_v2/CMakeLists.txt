cmake_minimum_required(VERSION 3.5)
project(workflow_node_v2)

# We do not use ament_python here.
# Only ament_cmake is required for Python installation.

find_package(ament_cmake REQUIRED)
find_package(rclpy REQUIRED)
find_package(std_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)

# Install Python package (workflow_node_v2 folder)
ament_python_install_package(${PROJECT_NAME})

# Install executables (main.py)
install(PROGRAMS
  ${PROJECT_NAME}/main.py
  DESTINATION lib/${PROJECT_NAME}
)

ament_package()

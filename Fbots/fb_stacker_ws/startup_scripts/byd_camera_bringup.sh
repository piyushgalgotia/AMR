#!/bin/bash
source /opt/ros/galactic/setup.bash

export RMW_IMPLEMENTATION=rmw_cyclonedds_cpp
export ROS_DOMAIN_ID=34
export CYCLONEDDS_URI=/home/lenovo/cyclone_profile.xml
cd /home/lenovo/bopt_ws

. install/setup.bash

DISPLAY=:0 xterm -title "CAM" -e ros2 launch realsense2_camera rs_launch.py rgb_camera.profile:=1280x720x6 depth_module.profile:=1280x720x6 enable_infra1:=true infra1_qos:=SENSOR_DATA &

sleep 5

ros2 param set /camera/camera depth_module.emitter_enabled 0

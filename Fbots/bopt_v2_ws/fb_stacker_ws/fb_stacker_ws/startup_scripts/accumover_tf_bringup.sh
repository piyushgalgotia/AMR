#!/bin/bash
source /opt/ros/humble/setup.bash

export RMW_IMPLEMENTATION=rmw_cyclonedds_cpp && export ROS_DOMAIN_ID=21 && export CYCLONEDDS_URI=/home/fbots/cyclone_profile.xml

cd /home/fbots/amr_50_v2_ws/

. install/setup.bash


# DISPLAY=:0 xterm -title "ros2 py bringup" -e ros2 launch byd_bringup byd_bringup_launch.py & 
ros2 launch accumover_description display.launch.py use_sim_time:=False #use_tf_static:=False
#!/bin/bash
sleep 10

export RMW_IMPLEMENTATION=rmw_cyclonedds_cpp
export ROS_DOMAIN_ID=21
# export CYCLONEDDS_URI=
# export CYCLONEDDS_URI=/home/nvidia/cyclone_profile.xml
#export CYCLONEDDS_URI=/home/nvidia/cyclone_profile_wifi.xml 




. /home/fbots/amr_50_v2_ws/install/setup.bash

ros2 launch pf_driver r2000.launch.py

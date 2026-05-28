#!/bin/bash
sleep 1

cd /home/fbots/amr_50_v2_ws/
source /opt/ros/humble/setup.bash 
. install/setup.bash

export RMW_IMPLEMENTATION=rmw_cyclonedds_cpp && export ROS_DOMAIN_ID=21 && export CYCLONEDDS_URI=/home/fbots/cyclone_profile.xml



sleep 10

# DISPLAY=:0 xterm -title "nav2_bringup" -e 
ros2 launch nav2_bringup localization_launch.py use_sim_time:=False autostart:=True map:=src/byd_bopt_navigation2/map/ground_floor_map_amcl.yaml params_file:=src/byd_bopt_navigation2/param/nav2_params.yaml 
# ros2 launch nav2_bringup localization_launch.py use_sim_time:=False autostart:=True map:=src/accumover_nav2/maps/accumover_1floor_final.yaml params_file:=src/accumover_nav2/params/nav2_params.yaml &

sleep 10

# ros2 run current_pose_publisher current_pose_publisher_node &
# ros2 run hand_controller_app_module hand_controller_app_module &


# cd /home/lenovo/bopt_ws/

# . install/setup.bash


# DISPLAY=:0 xterm -title "nav2_zones_bringup" -e ros2 launch nav2_bringup nav2_keepout_zones_launch.py use_sim_time:=False autostart:=True map:=src/accumover_nav2/maps/accumover_exibition_final.yaml params_file:=src/accumover_nav2/params/nav2_params.yaml speed_mask:=src/accumover_nav2/maps/accumover_exibition_speed.yaml keepout_mask:=src/accumover_nav2/maps/accumover_exibition_keepout.yaml & 


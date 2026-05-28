#!/bin/bash
sleep 1

export RMW_IMPLEMENTATION=rmw_cyclonedds_cpp
export ROS_DOMAIN_ID=21
export CYCLONEDDS_URI=/home/fbots/cyclone_profile.xml

cd /home/fbots/fb_stacker_ws/

. install/setup.bash

DISPLAY=:0 xterm -title "IMU" -e ros2 launch wit_ros2_imu rviz_and_imu.launch.py &

# DISPLAY=:0 xterm -title "R2000" -e 
ros2 launch pf_driver r2000.launch.py &

sleep 5

# DISPLAY=:0 xterm -title "SAFETY LIDARS" -e 
ros2 launch ldlidar_stl_ros2 ld19_safety.launch.py &

sleep 5

# DISPLAY=:0 xterm -title "FORKTIP LIDARS" -e 
ros2 launch ldlidar_stl_ros2 ld19_ft.launch.py &

sleep 5

# DISPLAY=:0 xterm -title "FORKTIP LIDARS" -e 
ros2 run zone_tracker_cpp start_zone_tracking --ros-args -p params:=/home/fbots/fb_stacker_ws/src/zone_tracker_cpp/src/zone_tracker_param.yaml -p use_current_pose:=True &

sleep 5

# DISPLAY=:0 xterm -title "BRINGUP" -e 
ros2 launch byd_bringup byd_bringup_launch.py &

sleep 10

# DISPLAY=:0 xterm -title "TF" -e 
ros2 launch byd_bopt_description display.launch.py use_sim_time:=False &

cansend can0 203#10 &

sleep 1

cansend can0 203#10 &

sleep 1

cansend can0 203#10 &
# robot start up complete

# DISPLAY=:0 xterm -title "LOCALIZATION" -e 
ros2 launch nav2_bringup localization_launch.py use_sim_time:=False autostart:=True map:=src/byd_bopt_navigation2/map/map_vivek_amcl.yaml params_file:=src/byd_bopt_navigation2/param/nav2_params.yaml 

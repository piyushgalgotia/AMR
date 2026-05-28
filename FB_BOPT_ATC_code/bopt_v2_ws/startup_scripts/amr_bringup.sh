#!/bin/bash
sleep 1

export RMW_IMPLEMENTATION=rmw_cyclonedds_cpp
export ROS_DOMAIN_ID=21
export CYCLONEDDS_URI=/home/fbots/cyclone_profile.xml

cd /home/fbots/bopt_v2_ws/

. install/setup.bash

# DISPLAY=:0 xterm -title "IMU" -e ros2 launch wit_ros2_imu rviz_and_imu.launch.py &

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
ros2 run zone_tracker_cpp start_zone_tracking --ros-args -p params:=/home/fbots/bopt_v2_ws/src/zone_tracker_cpp/src/zone_tracker_param.yaml -p use_current_pose:=True &

sleep 5

# DISPLAY=:0 xterm -title "BRINGUP" -e 
ros2 launch byd_bringup byd_bringup_launch.py &

sleep 10

# DISPLAY=:0 xterm -title "TF" -e 
ros2 launch byd_bopt_description display.launch.py use_sim_time:=False &

cansend can1 203#10 &

sleep 1

cansend can1 203#10 &

sleep 1

cansend can1 203#10 &
# robot start up complete

# DISPLAY=:0 xterm -title "LOCALIZATION" -e 
ros2 launch nav2_bringup localization_launch.py use_sim_time:=False autostart:=True map:=/home/fbots/bopt_v2_ws/src/workflow_node/map_details/atc_map_amcl.yaml params_file:=/home/fbots/bopt_v2_ws/src/byd_bopt_navigation2/param/nav2_params.yaml 
  



# # sleep 10

# # DISPLAY=:0 xterm -title "IMU" -e 
# ros2 launch microstrain_inertial_driver microstrain_launch.py configure:=true activate:=true imu_frame_id:=imu_link use_enu_frame:=true params_file:=/home/fbots/imu_params.yml &

# sleep 10


# . install/setup.bash

# ros2 launch pf_driver r2000.launch.py &
# # DISPLAY=:0 xterm -title "ros2 bringup" -e 
# ros2 launch motor_controllers controller.launch.py & 



# # DISPLAY=:0 xterm -title "ld19 bringup" -e 
# #ros2 launch ldlidar_stl_ros2 ld19.launch.py &




# sleep 10

# # . ~/amr_50_v2_ws/startup_scripts/accumover_tf_bringup.sh




# # DISPLAY=:0 xterm -title "TF" . ~/byd_tf_bringup.sh  -e  &

# #sleep 5

# #DISPLAY=:0 xterm -title "ros2 cpp bringup" -e ros2 launch byd_bringup_cpp byd_bringup_cpp.launch & 

# #ros2 launch byd_bopt_description display.launch.py use_sim_time:=False 

# #sleep 5


# #DISPLAY=:0 xterm -title "ros2 cpp bringup" -e ros2 launch byd_bringup_cpp byd_bringup_cpp.launch & 

# #sleep 5

# #DISPLAY=:0 xterm -title "bringup tf" -e ros2 launch byd_bopt_description display.launch.py use_sim_time:=False 



# # roscore

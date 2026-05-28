#!/usr/bin/env python3
from launch import LaunchDescription
from launch_ros.actions import Node

'''
Parameter Description:
---
- Set laser scan directon: 
  1. Set counterclockwise, example: {'laser_scan_dir': True}
  2. Set clockwise,        example: {'laser_scan_dir': False}
- Angle crop setting, Mask data within the set angle range:
  1. Enable angle crop fuction:
    1.1. enable angle crop,  example: {'enable_angle_crop_func': True}
    1.2. disable angle crop, example: {'enable_angle_crop_func': False}
  2. Angle cropping interval setting:
  - The distance and intensity data within the set angle range will be set to 0.
  - angle >= 'angle_crop_min' and angle <= 'angle_crop_max' which is [angle_crop_min, angle_crop_max], unit is degrees.
    example:
      {'angle_crop_min': 135.0}
      {'angle_crop_max': 225.0}
      which is [135.0, 225.0], angle unit is degrees.
'''

def generate_launch_description():
  # ======= LiDAR nodes =======

  # Left Front Tip - UPPER
  ldlidar_Lidar_LFTU = Node(
      package='ldlidar_stl_ros2',
      executable='ldlidar_stl_ros2_node',
      name='LD19_LFTU',
      output='screen',
      parameters=[
        {'product_name': 'LDLiDAR_LD19'},
        {'topic_name': 'Lidar_LFTU'},
        {'frame_id': 'Lidar_LFTU'},
        {'port_name': '/dev/Lidar_LFTU'},     # <-- set correct device path
        {'port_baudrate': 230400},
        {'laser_scan_dir': True},
        {'enable_angle_crop_func': True},
        {'angle_crop_min': 3.0},
        {'angle_crop_max': 183.0}
      ]
  )

  # Left Front Tip - LOWER
  ldlidar_Lidar_LFTL = Node(
      package='ldlidar_stl_ros2',
      executable='ldlidar_stl_ros2_node',
      name='LD19_LFTL',
      output='screen',
      parameters=[
        {'product_name': 'LDLiDAR_LD19'},
        {'topic_name': 'Lidar_LFTL'},
        {'frame_id': 'Lidar_LFTL'},
        {'port_name': '/dev/Lidar_LFTL'},     # <-- set correct device path
        {'port_baudrate': 230400},
        {'laser_scan_dir': True},
        {'enable_angle_crop_func': False},
        {'angle_crop_min': 135.0},
        {'angle_crop_max': 225.0}
      ]
  )

  # Right Front Tip - UPPER
  ldlidar_Lidar_RFTU = Node(
      package='ldlidar_stl_ros2',
      executable='ldlidar_stl_ros2_node',
      name='LD19_RFTU',
      output='screen',
      parameters=[
        {'product_name': 'LDLiDAR_LD19'},
        {'topic_name': 'Lidar_RFTU'},
        {'frame_id': 'Lidar_RFTU'},
        {'port_name': '/dev/Lidar_RFTU'},     # <-- set correct device path
        {'port_baudrate': 230400},
        {'laser_scan_dir': True},
        {'enable_angle_crop_func': True},
        {'angle_crop_min': 1.0},
        {'angle_crop_max': 181.0}
      ]
  )

  # Right Front Tip - LOWER
  ldlidar_Lidar_RFTL = Node(
      package='ldlidar_stl_ros2',
      executable='ldlidar_stl_ros2_node',
      name='LD19_RFTL',
      output='screen',
      parameters=[
        {'product_name': 'LDLiDAR_LD19'},
        {'topic_name': 'Lidar_RFTL'},
        {'frame_id': 'Lidar_RFTL'},
        {'port_name': '/dev/Lidar_RFTL'},     # <-- set correct device path
        {'port_baudrate': 230400},
        {'laser_scan_dir': True},
        {'enable_angle_crop_func': False},
        {'angle_crop_min': 35.0},
        {'angle_crop_max': 130.0}
      ]
  )

  # ======= Static TFs (adjust z for U/L if needed) =======
  # Format: x y z roll pitch yaw parent child

  base_link_to_Lidar_LFTU_tf_node = Node(
    package='tf2_ros',
    executable='static_transform_publisher',
    name='base_link_to_Lidar_LFTU',
    arguments=['0.135','0.19','0.0','-1.5707963267','3.1415926535','0','load_wheel_base_link','Lidar_LFTU']
  )

  base_link_to_Lidar_LFTL_tf_node = Node(
    package='tf2_ros',
    executable='static_transform_publisher',
    name='base_link_to_Lidar_LFTL',
    arguments=['0.135','0.19','0.0','-1.5707963267','3.1415926535','0','load_wheel_base_link','Lidar_LFTL']
  )

  base_link_to_Lidar_RFTU_tf_node = Node(
    package='tf2_ros',
    executable='static_transform_publisher',
    name='base_link_to_Lidar_RFTU',
    arguments=['0.135','-0.19','0.0','-1.5707963267','3.1415926535','0','load_wheel_base_link','Lidar_RFTU']
  )

  base_link_to_Lidar_RFTL_tf_node = Node(
    package='tf2_ros',
    executable='static_transform_publisher',
    name='base_link_to_Lidar_RFTL',
    arguments=['0.135','-0.19','0.0','-1.5707963267','3.1415926535','0','load_wheel_base_link','Lidar_RFTL']
  )

  # base_link_to_Lidar_LFTU_tf_node = Node(
  #   package='tf2_ros',
  #   executable='static_transform_publisher',
  #   name='base_link_to_Lidar_LFTU',
  #   arguments=['0.5','0.245','0.0','-1.5707963267','3.1415926535','0','load_wheel_base_link','Lidar_LFTU']
  # )

  # base_link_to_Lidar_LFTL_tf_node = Node(
  #   package='tf2_ros',
  #   executable='static_transform_publisher',
  #   name='base_link_to_Lidar_LFTL',
  #   arguments=['0.2','0.245','0.0','-1.5707963267','3.1415926535','0','load_wheel_base_link','Lidar_LFTL']
  # )

  # base_link_to_Lidar_RFTU_tf_node = Node(
  #   package='tf2_ros',
  #   executable='static_transform_publisher',
  #   name='base_link_to_Lidar_RFTU',
  #   arguments=['0.5','-0.245','0.0','-1.5707963267','3.1415926535','0','load_wheel_base_link','Lidar_RFTU']
  # )

  # base_link_to_Lidar_RFTL_tf_node = Node(
  #   package='tf2_ros',
  #   executable='static_transform_publisher',
  #   name='base_link_to_Lidar_RFTL',
  #   arguments=['0.2','-0.245','0.0','-1.5707963267','3.1415926535','0','load_wheel_base_link','Lidar_RFTL']
  # )

  # ======= Forktip processing nodes (unchanged) =======
  forktip_node_ds = Node(
    package='forktip_lidar_detection',
    namespace='',
    executable='forktip_lidar_node_ds',
    name='forktip_lidar_node_ds'
  )

  forktip_node_pap = Node(
    package='forktip_lidar_detection',
    namespace='',
    executable='forktip_lidar_node_pap',
    name='forktip_lidar_node_pap'
  )

  forktip_node_low = Node(
    package='forktip_lidar_detection',
    namespace='',
    executable='forktip_lidar_node_low',
    name='forktip_lidar_node_low'
  )

  # Define LaunchDescription variable
  ld = LaunchDescription()

  # Add LiDARs
  ld.add_action(ldlidar_Lidar_LFTU)
  ld.add_action(ldlidar_Lidar_LFTL)
  ld.add_action(ldlidar_Lidar_RFTU)
  ld.add_action(ldlidar_Lidar_RFTL)

  # Add TFs
  ld.add_action(base_link_to_Lidar_LFTU_tf_node)
  ld.add_action(base_link_to_Lidar_LFTL_tf_node)
  ld.add_action(base_link_to_Lidar_RFTU_tf_node)
  ld.add_action(base_link_to_Lidar_RFTL_tf_node)

  # Add forktip nodes
  ld.add_action(forktip_node_ds)
  ld.add_action(forktip_node_pap)
  ld.add_action(forktip_node_low)

  return ld

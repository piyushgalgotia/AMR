from launch import LaunchDescription
from launch_ros.actions import Node
import launch
from launch.substitutions import Command, LaunchConfiguration
import launch_ros
import os

def generate_launch_description():

    pkg_share = launch_ros.substitutions.FindPackageShare(package='byd_bopt_description').find('byd_bopt_description')
    default_model_path = os.path.join(pkg_share, 'src/description/byd_bopt_description.urdf')
    default_rviz_config_path = os.path.join(pkg_share, 'rviz/urdf_config.rviz')

    robot_state_publisher_node = launch_ros.actions.Node(
        package='robot_state_publisher',
        executable='robot_state_publisher',
        parameters=[{'robot_description': Command(['xacro ', LaunchConfiguration('model')])}]
    )
    joint_state_publisher_node = launch_ros.actions.Node(
        package='joint_state_publisher',
        executable='joint_state_publisher',
        name='joint_state_publisher',
        # condition=launch.conditions.UnlessCondition(LaunchConfiguration('gui'))
    )
    joint_state_publisher_gui_node = launch_ros.actions.Node(
        package='joint_state_publisher_gui',
        executable='joint_state_publisher_gui',
        name='joint_state_publisher_gui',
        condition=launch.conditions.IfCondition(LaunchConfiguration('gui'))
    )
    rviz_node = launch_ros.actions.Node(
        package='rviz2',
        executable='rviz2',
        name='rviz2',
        output='screen',
        arguments=['-d', LaunchConfiguration('rvizconfig')],
    )
    robot_localization_node = launch_ros.actions.Node(
        package='robot_localization',
        executable='ekf_node',
        name='ekf_filter_node',
        output='screen',
        parameters=[os.path.join(pkg_share, 'config/ekf.yaml'), {'use_sim_time': 'False'}]
    )
    
    return LaunchDescription([
        Node(
            package='current_pose_publisher',
            namespace='',
            executable='current_pose_publisher_node',
            name='current_pose_publisher'
        ),
        Node(
            package='safety_light',
            namespace='',
            executable='safety_light_node',
            name='safety_light_node'
        ),
        Node(
            package='bms_pkg',
            namespace='',
            executable='bms_node',
            name='bms_node'
        ),
        Node(
            package='lift_service',
            namespace='byd',
            executable='service',
            name='lift_service'
        ),
        # Node(
        #     package='stacker_lift_control',
        #     namespace='',
        #     executable='lift_controller_v2',
        #     name='stacker_lift_service'
        # ),
        Node(
            package='stacker_lift_control',
            namespace='',
            executable='lift_controller',
            name='stacker_lift_service'
        ),
        Node(
            package='byd_bringup_cpp',
            namespace='byd',
            executable='motor_controller',
            name='motor_controller'
        ),
        Node(
            package='byd_bringup_cpp',
            namespace='byd',
            executable='odom_publisher',
            name='byd_odom_pub'
        ),
        # Node(
        #     package='byd_bringup_cpp',
        #     # namespace='byd',
        #     executable='imu_data_modifier',
        #     name='imu_data_modifier'
        # ),
        Node(
            package='byd_bringup_cpp',
            namespace='byd',
            executable='odot_publisher',
            name='odot_pub'
        ),
        # Node(
        #     package='pallet_detection',
        #     namespace='',
        #     executable='forktip_check_continuous',
        #     name='forktip_check_continuous'
        # ),
        Node(
            package='hand_controller_app_module',
            namespace='',
            executable='hand_controller_app_module',
            name='hand_controller_app_module'
        ),
        Node(
            package='safety_demo',
            namespace='',
            executable='safety_node_viz',
            name='safety_demo'
        ),
        # Node(
        #     package='safety_sensors',
        #     namespace='byd',
        #     executable='field_change',
        #     name='safety_sensors'
        # ),
        # Node(
        #     package='pallet_detection',
        #     namespace='',
        #     executable='pallet_detection_tag_continuous',
        #     name='pallet_detection_tag_continuous'
        # ),
        Node(
            package='average_speed',
            namespace='byd',
            executable='average_speed_node',
            name='average_speed'
        ),
        # Node(
        #     package='safety_sensors',
        #     namespace='byd',
        #     executable='field_triggers',
        #     name='safety_triggers'
        # ),
        # Node(
        #     package='safety_sensors',
        #     namespace='byd',
        #     executable='can_sender',
        #     name='can_sender'
        # ),
        
        # Node(
        #     package='manual_auto_drive',
        #     namespace='byd',
        #     executable='man_drive',
        #     name='manual_drive'
        # ),
        Node(
            package='can_mailbox_reader',
            namespace='byd',
            executable='stat_check',
            name='status_checker'
        ),
        Node(
            package='can_heartbeat_monitor',
            namespace='byd',
            executable='can_heartbeat_monitor',
            name='can_heartbeat_monitor'
        ),
        Node(
            package='signal_strength',
            namespace='byd',
            executable='wifi_strength',
            name='Strength_checker'
        ),
        # Node(
        #     package='byd_error_handling',
        #     namespace='byd',
        #     executable='nav2_monitor_with_kidnap_detector',
        #     name='nav2_monitor_with_kidnap_detector'
        # ),
        Node(
            package='indicator_control',
            namespace='',
            executable='indicator_control_node',
            name='indicator_control_node'
        ),
        # launch.actions.DeclareLaunchArgument(name='gui', default_value='False',
        #                                     description='Flag to enable joint_state_publisher_gui'),
        # launch.actions.DeclareLaunchArgument(name='model', default_value=default_model_path,
        #                                     description='Absolute path to robot urdf file'),
        # launch.actions.DeclareLaunchArgument(name='rvizconfig', default_value=default_rviz_config_path,
        #                                     description='Absolute path to rviz config file'),
        # launch.actions.DeclareLaunchArgument(name='use_sim_time', default_value='False',
        #                                      description='Flag to enable use_sim_time'),
        # joint_state_publisher_node,
        # joint_state_publisher_gui_node,
        # robot_state_publisher_node,
        # robot_localization_node,
    ])

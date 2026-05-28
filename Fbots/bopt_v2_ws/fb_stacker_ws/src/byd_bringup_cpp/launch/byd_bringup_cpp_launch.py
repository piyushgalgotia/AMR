from launch import LaunchDescription
from launch_ros.actions import Node

def generate_launch_description():
    return LaunchDescription([
        Node(
            package='byd_bringup_cpp',
            namespace='byd',
            executable='odom_publisher',
            name='byd_odom_pub'
        ),
        Node(
            package='byd_bringup_cpp',
            namespace='byd',
            executable='imu_data_modifier',
            name='imu_data_mod'
        ),
        Node(
            package='byd_bringup_cpp',
            namespace='byd',
            executable='odot_publisher',
            name='odot_pub'
        ),
        # Node(
        #     package='turtlesim',
        #     namespace='turtlesim2',
        #     executable='turtlesim_node',
        #     name='sim'
        # ),
        # Node(
        #     package='turtlesim',
        #     executable='mimic',
        #     name='mimic',
        #     remappings=[
        #         ('/input/pose', '/turtlesim1/turtle1/pose'),
        #         ('/output/cmd_vel', '/turtlesim2/turtle1/cmd_vel'),
        #     ]
        # )
    ])
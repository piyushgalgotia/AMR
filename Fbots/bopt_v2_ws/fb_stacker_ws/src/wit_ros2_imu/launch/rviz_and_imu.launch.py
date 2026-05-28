import os

from launch import LaunchDescription
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():

    package_name = 'wit_ros2_imu'  # ⚠️ CHANGE THIS to your package

    pkg_share = FindPackageShare(package=package_name).find(package_name)

    # ------------------------
    # IMU node
    # ------------------------
    imu_node = Node(
        package='wit_ros2_imu',
        executable='wit_ros2_imu',
        name='imu',
        parameters=[
            {'port': '/dev/imu_usb'},
            {'baud': 9600}
        ],
        output='screen'
    )

    # ------------------------
    # EKF config
    # ------------------------
    ekf_yaml = os.path.join(pkg_share, 'config', 'ekf.yaml')

    # ekf_node = Node(
    #     package='robot_localization',
    #     executable='ekf_node',
    #     name='ekf_filter_node',
    #     output='screen',
    #     parameters=[ekf_yaml]
    # )

    return LaunchDescription([
        imu_node,
        # ekf_node
    ])

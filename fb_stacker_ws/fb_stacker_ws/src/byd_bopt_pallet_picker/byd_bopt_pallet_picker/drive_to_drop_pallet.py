#!/usr/bin/env python3

import subprocess
import sys
import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Twist, Pose
from nav_msgs.msg import Odometry
from geometry_msgs.msg import PoseStamped
import tf2_ros
import math
import time
from rclpy.qos import QoSProfile, QoSReliabilityPolicy


class DropPalletNode(Node):
    def __init__(self, goal_pose: Pose):
        super().__init__('drop_pallet_node')
        self.goal_pose = goal_pose
        self.cmd_vel_pub = self.create_publisher(Twist, '/cmd_vel', 10)
        qos_settings = QoSProfile(depth=10)
        qos_settings.reliability = QoSReliabilityPolicy.BEST_EFFORT
        self.pose_sub = self.create_subscription(PoseStamped, '/current_pose', self.amcl_pose_callback, qos_settings)
        self.amcl_pose = None

        self.xy_goal_tolerance = 0.03
        self.yaw_goal_tolerance = 0.03
        self.success = False

        self.timer_period = 0.1  # 10 Hz
        self.timer = self.create_timer(self.timer_period, self.pose_correction)

        self.linear_speed = 0.3  # m/s
        self.prev_distance_to_goal = None
        self.min_distance_to_goal = float('inf')  # Initialize as infinity

    def amcl_pose_callback(self, msg: PoseStamped):
        self.amcl_pose = msg.pose
        # self.get_logger().info('Received AMCL pose: {}'.format(self.amcl_pose))

    def pose_correction(self):
        if self.amcl_pose is None:
            self.get_logger().info("Waiting for initial pose...")

        else:
            distance_to_goal = self.calculate_distance_to_goal()

            if distance_to_goal < self.min_distance_to_goal:
                self.min_distance_to_goal = distance_to_goal
            else:
                self.success = True
                self.get_logger().info("Reached minimum distance to goal. Stopping...")
                self.send_stop_command()
                self.timer.cancel()
                return

            cmd_vel_msg = Twist()
            self.get_logger().info("Dropping Pallet... " + str(distance_to_goal))

            if distance_to_goal > self.xy_goal_tolerance:
                # Proportional control
                kp = 1  # The proportional constant. This needs to be tuned according to your specific robot and environment.
                cmd_vel_msg.linear.x = kp * distance_to_goal
                # Clip the command velocity to the maximum linear speed
                cmd_vel_msg.linear.x = min(cmd_vel_msg.linear.x, self.linear_speed)
                self.cmd_vel_pub.publish(cmd_vel_msg)

            else:
                self.success = True
                self.get_logger().info("XY correction successful.")
                self.send_stop_command()
                self.timer.cancel()

    def send_stop_command(self):
        stop_msg = Twist()
        stop_msg.linear.x = 0.0
        self.cmd_vel_pub.publish(stop_msg)

    def calculate_distance_to_goal(self):
        dx = self.goal_pose.position.x - self.amcl_pose.position.x
        dy = self.goal_pose.position.y - self.amcl_pose.position.y
        return math.sqrt(dx * dx + dy * dy)

def main(args=None):
    rclpy.init(args=args)

    if len(sys.argv) < 3:
        print("Usage: ros2 run <your_package_name> drive_to_drop_pallet x y")
        return

    goal_pose = Pose()
    goal_pose.position.x = float(sys.argv[1])
    goal_pose.position.y = float(sys.argv[2])
    # goal_pose.orientation.z = float(sys.argv[3])
    # goal_pose.orientation.w = float(sys.argv[4])

    drop_pallet_node = DropPalletNode(goal_pose)

    while rclpy.ok() and not drop_pallet_node.success:
        rclpy.spin_once(drop_pallet_node)

    drop_pallet_node.destroy_node()

if __name__ == '__main__':
    main()

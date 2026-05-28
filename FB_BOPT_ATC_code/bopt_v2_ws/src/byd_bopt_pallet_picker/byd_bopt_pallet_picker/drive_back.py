#!/usr/bin/env python3

import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
import math

class DriveBackNode(Node):
    def __init__(self):
        super().__init__('drive_back_node')
        self.publisher = self.create_publisher(Twist, 'cmd_vel', 10)
        self.subscription = self.create_subscription(
            Odometry, 'odometry/filtered', self.odom_callback, 10)
        self.linear_speed = -0.3  # m/s
        self.distance_to_move = 1.2  # m
        self.current_odom = None
        self.start_position = None
        self.timer = self.create_timer(0.01, self.timer_callback)
        self.distance_reached = False


    def odom_callback(self, msg):
        self.current_odom = msg
        if self.start_position is None:
            self.start_position = self.current_odom.pose.pose.position

    def timer_callback(self):
        if self.start_position is not None and self.current_odom is not None:
            current_position = self.current_odom.pose.pose.position
            distance_traveled = math.sqrt((current_position.x - self.start_position.x)**2 +
                                          (current_position.y - self.start_position.y)**2)

            if distance_traveled >= self.distance_to_move:
                # Stop the robot
                twist_msg = Twist()
                twist_msg.linear.x = 0.0
                self.publisher.publish(twist_msg)
                self.timer.cancel()
                self.distance_reached = True


            else:
                twist_msg = Twist()
                twist_msg.linear.x = self.linear_speed
                self.publisher.publish(twist_msg)

def main(args=None):
    rclpy.init(args=args)
    drive_back_node = DriveBackNode()
    while rclpy.ok() and not drive_back_node.distance_reached:
        rclpy.spin_once(drive_back_node)

    drive_back_node.destroy_node()
    rclpy.shutdown()

if __name__ == '__main__':
    main()
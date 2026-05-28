#!/usr/bin/env python3

import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Twist
import time

class SpinLeftNode(Node):
    def __init__(self):
        super().__init__('spin_left_node')
        self.publisher = self.create_publisher(Twist, 'cmd_vel', 10)
        self.angular_speed = 0.06  # rad/s
        self.angle_to_turn = 0.35  # rad

    def spin_left_robot(self):
        time_to_turn = self.angle_to_turn / self.angular_speed
        start_time = time.time()

        twist_msg = Twist()
        twist_msg.angular.z = self.angular_speed

        while time.time() - start_time < time_to_turn:
            self.publisher.publish(twist_msg)
            time.sleep(0.1)

        # Stop the robot
        twist_msg.angular.z = 0.0
        self.publisher.publish(twist_msg)
        time.sleep(1)

def main(args=None):
    rclpy.init(args=args)
    spin_left_node = SpinLeftNode()
    spin_left_node.spin_left_robot()
    rclpy.shutdown()

if __name__ == '__main__':
    main()

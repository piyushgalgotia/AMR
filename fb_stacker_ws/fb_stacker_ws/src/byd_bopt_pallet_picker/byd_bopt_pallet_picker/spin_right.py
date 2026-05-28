#!/usr/bin/env python3

import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Twist
import time

class SpinRightNode(Node):
    def __init__(self):
        super().__init__('spin_left_node')
        self.publisher = self.create_publisher(Twist, 'cmd_vel', 10)
        self.angular_speed = -0.1  # rad/s
        self.angle_to_turn = 0.3  # rad

    def spin_right_robot(self):
        time_to_turn = abs(self.angle_to_turn / self.angular_speed)
        start_time = time.time()

        twist_msg = Twist()
        twist_msg.angular.z = self.angular_speed

        while time.time() - start_time < time_to_turn:
            self.publisher.publish(twist_msg)
            time.sleep(0.1)

        # Stop the robot
        twist_msg.angular.z = 0.0
        self.publisher.publish(twist_msg)

def main(args=None):
    rclpy.init(args=args)
    spin_right_node = SpinRightNode()
    spin_right_node.spin_right_robot()
    rclpy.shutdown()

if __name__ == '__main__':
    main()

#!/usr/bin/env python3

import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Twist
import time

class DriveAheadNode(Node): #continous check forktip sensor
    def __init__(self):
        super().__init__('drive_ahead_node')
        self.publisher = self.create_publisher(Twist, 'cmd_vel', 10)
        self.linear_speed = 0.1  # m/s
        self.distance_to_move = 0.2  # m

    def drive_ahead_robot(self):
        time_to_travel = self.distance_to_move / self.linear_speed
        start_time = time.time()

        twist_msg = Twist()
        twist_msg.linear.x = self.linear_speed

        while time.time() - start_time < time_to_travel:
            self.publisher.publish(twist_msg)
            # time.sleep(0.1)

        # Stop the robot
        twist_msg.linear.x = 0.0
        self.publisher.publish(twist_msg)

def main(args=None):
    rclpy.init(args=args)
    drive_ahead_node = DriveAheadNode()
    drive_ahead_node.drive_ahead_robot()
    rclpy.shutdown()

if __name__ == '__main__':
    main()


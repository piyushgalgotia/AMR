#!/usr/bin/env python3

import rclpy
from rclpy.node import Node
from std_msgs.msg import String
from geometry_msgs.msg import Twist
import time

class DriveForPalletNode(Node):
    def __init__(self):
        super().__init__('drive_for_pallet_node')
        self.subscription = self.create_subscription(
            String,
            '/byd/can_odot_data',
            self.stop_callback,
            10)
        self.publisher = self.create_publisher(Twist, 'cmd_vel', 10)
        #first byte 0 is for back sensor, second byte 0,1,2,3 for front sensors
        self.stopped = False
        # self.timer = self.create_timer(0.05, self.stop_callback)  # 100Hz rate
    
    def drive_ahead(self):
        drive_cmd = Twist()
        drive_cmd.linear.x = 0.15  # Set the desired linear velocity here
        self.publisher.publish(drive_cmd)

    def stop_driving(self):
        stop_cmd = Twist()
        stop_cmd.linear.x = 0.0  # Set the linear velocity to zero
        self.publisher.publish(stop_cmd)
        self.stopped = True

    def stop_callback(self, msg):
        self.get_logger().info(f'Received message: "{msg.data}"')
        # self.get_logger().info(len(msg.data.split(' ')[1][0]))
        if (len(msg.data.split(' ')[1]) == 1):
            self.get_logger().info(msg.data.split(' ')[1][0])
            self.stop_driving()
        else:
            self.drive_ahead()  # Start driving ahead by default
            time.sleep(0.1)


def main(args=None):

    rclpy.init(args=args)
    drive_for_pallet_node = DriveForPalletNode()

    while rclpy.ok() and not drive_for_pallet_node.stopped:
        rclpy.spin_once(drive_for_pallet_node)

    drive_for_pallet_node.destroy_node()
    rclpy.shutdown()

if __name__ == '__main__':
    main()


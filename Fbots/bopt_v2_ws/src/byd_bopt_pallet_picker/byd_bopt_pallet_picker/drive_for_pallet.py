#!/usr/bin/env python3

import math
import rclpy
from rclpy.node import Node
from std_msgs.msg import String
from geometry_msgs.msg import Twist, PoseStamped
import time
from nav_msgs.msg import Odometry  # Import the Odometry message type
from rclpy.qos import QoSProfile, QoSHistoryPolicy, QoSReliabilityPolicy

class DriveForPalletNode(Node):
    def __init__(self):
        super().__init__('drive_for_pallet_node')
        qos = QoSProfile(history=QoSHistoryPolicy.KEEP_LAST, depth=10)
        qos.reliability = QoSReliabilityPolicy.BEST_EFFORT

        self.subscription = self.create_subscription(
            String,
            '/byd/can_odot_data',
            self.stop_callback,
            qos)
         # Update subscription to use /current_pose topic and PoseStamped messages
        qos_settings = QoSProfile(depth=10)
        qos_settings.reliability = QoSReliabilityPolicy.BEST_EFFORT
        self.pose_sub = self.create_subscription(
            PoseStamped,
            '/current_pose',
            self.current_pose_callback,
            qos_settings)
        self.publisher = self.create_publisher(Twist, 'cmd_vel', 10)
        #first byte 0 is for back sensor, second byte 0,1,2,3 for front sensors
        self.stopped = False
        # self.timer = self.create_timer(0.05, self.stop_callback)  # 100Hz rate
        self.pallet_located = False
        self.start_time = time.time()
        self.countdown = 15
        self.distance_threshold = 2.0
        self.start_position = None
    
    def drive_ahead(self):
        drive_cmd = Twist()
        drive_cmd.linear.x = 0.3  # Set the desired linear velocity here
        self.publisher.publish(drive_cmd)

    def stop_driving(self):
        stop_cmd = Twist()
        stop_cmd.linear.x = 0.0  # Set the linear velocity to zero
        self.publisher.publish(stop_cmd)
        self.stopped = True
    
    def current_pose_callback(self, msg):
        if self.start_position is None:
            # Store the initial position
            self.start_position = msg.pose.position

        if not self.stopped:
            current_position = msg.pose.position
            distance_driven = math.sqrt(
                (current_position.x - self.start_position.x) ** 2 +
                (current_position.y - self.start_position.y) ** 2)

            if distance_driven > self.distance_threshold:
                self.stop_driving()
                # No pallet found

    def stop_callback(self, msg):
        self.get_logger().info(f'Received message: "{msg.data}"')
        sensor_data = msg.data.split(' ')[1]
        back_left_sensor_byte = sensor_data[0] #back sensors
        back_right_sensor_byte = sensor_data[-1] #forktip sensors
        # self.get_logger().info(str(time.time())+ '  '+ str(self.start_time + self.countdown))

        if back_left_sensor_byte in ["1", "2", "3"] or back_right_sensor_byte in ["1", "2", "3"]:
            self.drive_ahead()
        
        if back_left_sensor_byte in ["0"] or back_right_sensor_byte in ["0"] or len(sensor_data) == 1:
            self.stop_driving()
            self.get_logger().info(f'True')
            print('True')

            
        if time.time() > self.start_time + self.countdown:
            self.stop_driving()
            self.get_logger().info(f'False')
            print('False')
            #couldnt locate pallet 
    


def main(args=None):

    rclpy.init(args=args)
    drive_for_pallet_node = DriveForPalletNode()

    while rclpy.ok() and not drive_for_pallet_node.stopped:
        rclpy.spin_once(drive_for_pallet_node)

    drive_for_pallet_node.destroy_node()
    rclpy.shutdown()

if __name__ == '__main__':
    main()


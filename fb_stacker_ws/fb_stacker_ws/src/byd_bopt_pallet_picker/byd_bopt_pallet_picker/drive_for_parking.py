#!/usr/bin/env python3

import math
import rclpy
from rclpy.node import Node
from std_msgs.msg import String
from geometry_msgs.msg import Twist
import time
from nav_msgs.msg import Odometry  # Import the Odometry message type
from rclpy.qos import QoSProfile, QoSHistoryPolicy, QoSReliabilityPolicy

class DriveForParkingNode(Node):
    def __init__(self):
        super().__init__('drive_for_parking_node')
        qos = QoSProfile(history=QoSHistoryPolicy.KEEP_LAST, depth=10)
        qos.reliability = QoSReliabilityPolicy.BEST_EFFORT

        self.subscription = self.create_subscription(
            String,
            '/byd/can_odot_data',
            self.stop_callback,
            qos)
        self.subscription = self.create_subscription(
            Odometry,  # Subscribe to Odometry message
            'odometry/filtered',  # Change the topic name to your actual odometry topic
            self.odometry_callback,  # Use the odometry callback
            10)
        self.publisher = self.create_publisher(Twist, 'cmd_vel', 10)
        #first byte 0 is for back sensor, second byte 0,1,2,3 for front sensors
        self.stopped = False
        # self.timer = self.create_timer(0.05, self.stop_callback)  # 100Hz rate
        self.parking_located = False
        self.start_time = time.time()
        self.countdown = 15
        self.distance_threshold = 1.9  
        self.start_position = None
        self.max_speed = 0.3
        self.min_speed = 0.1
        self.Kp = 2*(self.max_speed - self.min_speed) / self.distance_threshold

    
    def drive_ahead(self, distance_driven):
        drive_cmd = Twist()

        # Proportional control: compute the desired speed based on distance_remaining
        speed = self.max_speed - self.Kp * distance_driven
        speed = max(min(speed, self.max_speed), self.min_speed)  # Clamp the speed between min_speed and max_speed

        drive_cmd.linear.x = speed  # Set the desired linear velocity here
        self.publisher.publish(drive_cmd)

    def stop_driving(self):
        stop_cmd = Twist()
        stop_cmd.linear.x = 0.0  # Set the linear velocity to zero
        self.publisher.publish(stop_cmd)
        self.stopped = True
    
    def odometry_callback(self, msg):
        if self.start_position is None:
            self.start_position = msg.pose.pose.position

        if not self.stopped:
            current_position = msg.pose.pose.position
            distance_driven = math.sqrt(
                (current_position.x - self.start_position.x) ** 2 +
                (current_position.y - self.start_position.y) ** 2)
            
            distance_remaining = self.distance_threshold - distance_driven
            self.drive_ahead(distance_driven)

            if distance_driven > self.distance_threshold:
                self.stop_driving()

    def stop_callback(self, msg):
        # self.get_logger().info(f'Received message: "{msg.data}"')
        sensor_data = msg.data.split(' ')[1]
        back_sensor_byte = sensor_data[0] #back sensors
        front_sensor_byte = sensor_data[-1] #forktip sensors
        # self.get_logger().info(str(time.time())+ '  '+ str(self.start_time + self.countdown))

        # if self.parking_located:
        if len(sensor_data) == 1 or back_sensor_byte in ["0", "1", "2"]: 
            self.stop_driving()
            self.get_logger().info(f'True')
            print('True')
            #parking found and ready to be loaded
    # else:
        # if front_sensor_byte == "0" and back_sensor_byte != "0":
        #     self.parking_located = True
        #     self.drive_ahead()

        # elif front_sensor_byte in ["1", "2", "3"] and back_sensor_byte != "0":
        #     self.drive_ahead()
            
        if time.time() > self.start_time + self.countdown:
            self.stop_driving()
            self.get_logger().info(f'False')
            print('False')
            #couldnt locate parking 
        


def main(args=None):

    rclpy.init(args=args)
    drive_for_parking_node = DriveForParkingNode()

    while rclpy.ok() and not drive_for_parking_node.stopped:
        rclpy.spin_once(drive_for_parking_node)

    drive_for_parking_node.destroy_node()
    rclpy.shutdown()

if __name__ == '__main__':
    main()


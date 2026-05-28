import rclpy
from rclpy.node import Node
import os
from std_msgs.msg import String
from geometry_msgs.msg import PoseStamped
import sqlite3
import time
from rclpy.qos import QoSProfile, QoSHistoryPolicy, QoSReliabilityPolicy, QoSDurabilityPolicy

pallet_located = False
reached=False
status="False"
class ForktipSubscriber(Node):

    def __init__(self):
        super().__init__('forktip_subscriber')
        
         # prevent unused variable warning
        qos_profile = QoSProfile(
            history=QoSHistoryPolicy.KEEP_LAST,
            depth=10,
            reliability=QoSReliabilityPolicy.BEST_EFFORT,
            durability=QoSDurabilityPolicy.VOLATILE)
        self.subscription = self.create_subscription(
            String,
            '/byd/can_odot_data',
            self.listener_callback,
            qos_profile=qos_profile)
        
        self.subscription 
        


    def listener_callback(self, msg):
        if (msg):
            sensor_data = msg.data.split(' ')[1]
            back_sensor_byte = sensor_data[0] #back sensors
            front_sensor_byte = sensor_data[-1] #forktip sensors
            global reached
            global pallet_located
            global status
            if reached:
                if front_sensor_byte == "0" and back_sensor_byte != "0":
                    pallet_located = True
                    
                elif front_sensor_byte in ["1", "2", "3"] and back_sensor_byte != "0":
                    pass
                
            else:
                if len(sensor_data) == 1 or back_sensor_byte in ["1", "2"]: 
                    # self.stop_driving()
                    reached=True
                    #pallet found and ready to be loaded
                
            if pallet_located and reached:
                status="True"  
        print(msg)    
def spin():
    global status 
    # print("forktip_sensor------>",status)
    forktip_subscriber = ForktipSubscriber()
    rclpy.spin_once(forktip_subscriber,timeout_sec=20)  
    # print("forktip_sensor------>",status)
    time.sleep(20)
    return status
                   


def forktip_main(args=None):
    if not rclpy.ok():  
        rclpy.init(args=args)
    
          
    global status
    minimal_subscriber = ForktipSubscriber()
    # print("forktip_sensor------>",status)
    # executor = rclpy.executors.SingleThreadedExecutor()
    # executor.add_node(minimal_subscriber)
    # executor.spin()
    # executor.remove_node(minimal_subscriber)
    start_time = time.time()
    try:
        while rclpy.ok():
            rclpy.spin_once(minimal_subscriber, timeout_sec=0.1)  # Spin for a short time
            elapsed_time = time.time() - start_time

            if elapsed_time > 20:  # Check if 20 seconds have passed
                break
    except KeyboardInterrupt:
        pass
        

    # Destroy the node explicitly
    # (optional - otherwise it will be done automatically
    # when the garbage collector destroys the node object)
    
    minimal_subscriber.destroy_node()
    # rclpy.shutdown()
    # print("forktip_sensor------>",status)
    return status   

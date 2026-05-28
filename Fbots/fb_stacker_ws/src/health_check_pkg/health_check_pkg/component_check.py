import rclpy
from rclpy.node import Node

from std_msgs.msg import String
from geometry_msgs.msg import PoseStamped
from sensor_msgs.msg import Imu,Image,LaserScan
from nav_msgs.msg import Odometry
from rclpy.qos import QoSProfile, QoSHistoryPolicy, QoSReliabilityPolicy, QoSDurabilityPolicy
import sys
check_status="False"
class TopicSubscriber(Node):

    def __init__(self,component):
        super().__init__('topic_subscriber')
        self.qos_profile = QoSProfile(
            history=QoSHistoryPolicy.KEEP_LAST,
            depth=10,
            reliability=QoSReliabilityPolicy.BEST_EFFORT,
            durability=QoSDurabilityPolicy.VOLATILE)
        global check_status
        check_status="False"
        self.valid_component=True
        self.message_recieved=False
        self.check(component)
        
        
        
        
        
        
        # self.subscription  # prevent unused variable warning
        # self.subscription1
    def check(self,compo):
        if compo=="Navigation_Laser":
            self.subscription_laser = self.create_subscription(
            LaserScan,
            '/scan',
            self.laser,
            self.qos_profile)
            self.subscription_laser
        elif compo=="Left_Safety_Sensor":
            self.subscription_laser_left = self.create_subscription(
            LaserScan,
            '/Lidar_1',
            self.laser_left,
            self.qos_profile)
            self.subscription_laser_left
        elif compo=="Right_Safety_Sensor":
            self.subscription_laser_right = self.create_subscription(
            LaserScan,
            '/Lidar_2',
            self.laser_right,
            self.qos_profile)
            self.subscription_laser_right
        elif compo=="Non_Forkside_Safety_Sensor":
            self.subscription_laser_back = self.create_subscription(
            LaserScan,
            '/Lidar_4',
            self.laser_back,
            self.qos_profile)
            self.subscription_laser_back
        elif compo=="Forkside_Safety_Sensor":
            self.subscription_laser_front = self.create_subscription(
            LaserScan,
            '/Lidar_3',
            self.laser_front,
            self.qos_profile)
            self.subscription_laser_front 
        elif compo=="Right_Forktip_Sensor":
            self.subscription_laser_forktip = self.create_subscription(
            LaserScan,
            '/Lidar_RFT',
            self.laser_forktip,
            self.qos_profile)
            self.subscription_laser_forktip
        elif compo=="Left_Forktip_Sensor":
            self.subscription_laser_forktip = self.create_subscription(
            LaserScan,
            '/Lidar_LFT',
            self.laser_forktip,
            self.qos_profile)
            self.subscription_laser_forktip              
        elif compo=="IMU":  
            self.subscription_imu = self.create_subscription(
            Imu,
            '/imu/data',
            self.imu,
            self.qos_profile)
            self.subscription_imu 
        elif compo=="camera":
            
            self.subscription_camera = self.create_subscription(
            Image,
            '/camera/image',
            self.camera,
            self.qos_profile)
            self.subscription_camera
            # print("reached")

        elif compo=="brakes":
            self.subscription_brakes = self.create_subscription(
            Odometry,
            '/byd/byd_cpp_odometry',
            self.brakes,
            self.qos_profile)
            self.subscription_brakes
        elif compo=="wifi":
            self.subscription_wifi = self.create_subscription(
            String,
            '/byd/wifi_signal_level',
            self.wifi_signal,
            self.qos_profile)
            self.subscription_wifi    
        elif compo=="can-bus":
            # print("valid")
            self.subscription_can_bus = self.create_subscription(
            String,
            '/byd/can_status',
            self.can_bus,
            self.qos_profile)
            self.subscription_can_bus      
        else:
            self.valid_component=False
            



    def laser(self, msg):
        global check_status
        print("reached")
        if(msg):
            check_status="True"
            self.message_recieved=True
            self.destroy_subscription(self.subscription_laser)
    def laser_right(self, msg):
        global check_status
        if(msg):
            check_status="True"
            self.message_recieved=True
            self.destroy_subscription(self.subscription_laser_right)
    def laser_left(self, msg):
        global check_status
        if(msg):
            check_status="True"
            self.message_recieved=True
            self.destroy_subscription(self.subscription_laser_left)
    def laser_front(self, msg):
        global check_status
        if(msg):
            check_status="True"
            self.message_recieved=True
            self.destroy_subscription(self.subscription_laser_front)
    def laser_back(self, msg):
        global check_status
        if(msg):
            check_status="True"
            self.message_recieved=True
            self.destroy_subscription(self.subscription_laser_back)  
    def laser_forktip(self, msg):
        global check_status
        if(msg):
            check_status="True"
            self.message_recieved=True
            self.destroy_subscription(self.subscription_laser_forktip)                                        

    def wifi_signal(self, msg):
        global check_status
        if(msg):
            check_status="True"
            self.message_recieved=True
            self.destroy_subscription(self.subscription_wifi)

    def can_bus(self, msg):
        global check_status
        # print(msg)
        check_status="True" 
        self.message_recieved=True               
        self.destroy_subscription(self.subscription_can_bus)
        
    def forktip_sensors(self,msg):
        global check_status
        if (msg):
            self.message_recieved=True               
            sensor_data = msg.data.split(' ')[1]
            back_sensor_byte = sensor_data[0] #back sensors
            front_sensor_byte = sensor_data[-1] #forktip sensors
            self.pallet_located = False
            self.reached=False
            if self.pallet_located:
                if len(sensor_data) == 1 or back_sensor_byte in ["1", "2"]: 
                    
                    self.reached=True
                    #pallet found and ready to be loaded
            else:
                if front_sensor_byte == "0" and back_sensor_byte != "0":
                    self.pallet_located = True
                    
                elif front_sensor_byte in ["1", "2", "3"] and back_sensor_byte != "0":
                    pass  
                      

        

    def camera(self, msg):
        global check_status
        # print("reached1")
        if(msg):
            check_status="True"
            self.message_recieved=True    
            self.destroy_subscription(self.subscription_camera)
        # self.get_logger().info('I heard: "%s"' % msg)

    def imu(self, msg):
        global check_status
        if(msg):
            check_status="True"
            self.message_recieved=True
            self.destroy_subscription(self.subscription_imu)

    def brakes(self, msg):
        global check_status
        if(msg):
            check_status="True" 
            self.message_recieved=True
            self.destroy_subscription(self.subscription_brakes)

    # def check_subscription_once(self):
    #     rclpy.spin_once(self, timeout_sec=1.0)
    #     if not self.received_message:
    #         self.get_logger().info("No data received. Shutting down.")
    #         self.destroy_subscription(self.subscription)
                              


def main(args=None):
    rclpy.init(args=args)

    # print(len(sys.argv))
    if len(sys.argv) < 1:
        print("Usage: ros2 run <your_package_name> component_check <component> ")
        rclpy.shutdown()
        return
    component=sys.argv[1]
    # print(component)
    if component==None:
        rclpy.shutdown()
        return
    # if not rclpy.ok():  
    #     rclpy.init(args=args)
    
          

    minimal_subscriber = TopicSubscriber(component)
    if minimal_subscriber.valid_component:
        try:
            rclpy.spin_once(minimal_subscriber, timeout_sec=2.0)
        finally:
            pass

        

    # Destroy the node explicitly
    # (optional - otherwise it will be done automatically
    # when the garbage collector destroys the node object)
    global check_status
    if minimal_subscriber.valid_component==True and check_status=="False":
        check_status="No data on the topic"
    minimal_subscriber.destroy_node()
    rclpy.shutdown()
    return check_status


# if __name__ == '__main__':
#     main()

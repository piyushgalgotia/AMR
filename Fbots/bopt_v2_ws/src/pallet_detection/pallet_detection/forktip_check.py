import rclpy
from rclpy.node import Node
from std_msgs.msg import String
from geometry_msgs.msg import Twist
from rclpy.qos import QoSProfile, QoSHistoryPolicy, QoSReliabilityPolicy, QoSDurabilityPolicy

object_detected = False

class ForktipSubscriber(Node):

    def __init__(self):
        super().__init__('forktip_subscriber')

        # Quality of Service profile for subscription
        qos_profile = QoSProfile(
            history=QoSHistoryPolicy.KEEP_LAST,
            depth=10,
            reliability=QoSReliabilityPolicy.BEST_EFFORT,
            durability=QoSDurabilityPolicy.VOLATILE)
        
        # Subscribe to sensor data
        self.subscription = self.create_subscription(
            String,
            '/byd/can_odot_data',
            self.listener_callback,
            qos_profile=qos_profile)

        # Publisher to stop the robot
        self.publisher_ = self.create_publisher(Twist, 'cmd_vel', 10)

    def listener_callback(self, msg):
        global object_detected
        if msg:
            sensor_data = msg.data.split(' ')[1]
            front_sensor_byte = sensor_data[-1]  # forktip sensors
            if front_sensor_byte in ["0", "1", "2"]:
                object_detected = True
                self.stop_robot()

    def stop_robot(self):
        # Create a Twist message to stop the robot
        twist = Twist()
        twist.linear.x = 0.0
        twist.angular.z = 0.0
        self.publisher_.publish(twist)
        self.get_logger().info('Stopping the robot due to object detection.')

def main(args=None):
    rclpy.init(args=args)
    forktip_subscriber = ForktipSubscriber()

    # Spin the node continuously
    rclpy.spin(forktip_subscriber)

    # Cleanup and shutdown
    forktip_subscriber.destroy_node()
    rclpy.shutdown()

if __name__ == '__main__':
    main()

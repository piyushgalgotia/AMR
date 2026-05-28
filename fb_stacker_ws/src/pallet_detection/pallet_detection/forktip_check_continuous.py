import rclpy
from rclpy.node import Node
from std_msgs.msg import String, Bool
from rclpy.qos import QoSProfile, QoSHistoryPolicy, QoSReliabilityPolicy, QoSDurabilityPolicy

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

        # Publisher to publish the object detection status (True or False)
        self.status_publisher = self.create_publisher(Bool, 'forktip_status', 10)

    def listener_callback(self, msg):
        if msg:
            sensor_data = msg.data.split(' ')[1]
            front_sensor_byte = sensor_data[-1]  # assuming the last byte is from forktip sensors
            object_detected = front_sensor_byte in ["0", "1", "2"]
            self.publish_status(object_detected)

    def publish_status(self, detected):
        status = Bool()
        status.data = detected
        self.status_publisher.publish(status)
        if detected:
            self.get_logger().info('Object detected: True')
        else:
            self.get_logger().info('Object detected: False')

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

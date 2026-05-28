import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, QoSHistoryPolicy, QoSReliabilityPolicy
from std_msgs.msg import String


class CurrentOdotStateNode(Node):
    def __init__(self):
        super().__init__('current_odot_state_node')
        qos = QoSProfile(history=QoSHistoryPolicy.KEEP_LAST, depth=10)
        qos.reliability = QoSReliabilityPolicy.BEST_EFFORT
        self.subscription = self.create_subscription(String, '/byd/can_odot_data', self.odot_callback, qos)        
        self.sensor_data = None
        self.back_sensor_byte = None
        self.front_sensor_byte = None
   
    def odot_callback(self, msg):
        # self.get_logger().info(f'Received message: "{msg.data}"')
        sensor_data = msg.data.split(' ')[1]
        self.back_sensor_byte = sensor_data[0] #back sensors
        self.front_sensor_byte = sensor_data[-1] #forktip sensors
        self.sensor_data = msg.data.split(' ')


def get_current_odot_state():
    node = CurrentOdotStateNode()
    while rclpy.ok():
        rclpy.spin_once(node)
        if node.sensor_data is not None:
            break
    front_sensor_byte = node.front_sensor_byte
    back_sensor_byte = node.back_sensor_byte
    # print('fetched current pose:',current_formatted_pose)
    node.destroy_node()
    return front_sensor_byte, back_sensor_byte
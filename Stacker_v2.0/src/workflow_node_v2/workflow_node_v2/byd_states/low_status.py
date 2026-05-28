import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, QoSReliabilityPolicy
from std_msgs.msg import Bool

class LowNode(Node):
    def __init__(self):
        super().__init__('low_field_oocupied_node')
        qos_settings = QoSProfile(depth=10)
        qos_settings.reliability = QoSReliabilityPolicy.BEST_EFFORT
        
        self.pose_sub = self.create_subscription(Bool, '/low_field_status', self.low_callback, qos_settings)
        self.low_status=False

    def low_callback(self, msg):
        self.low_status = msg.data

def get_low_status():
    node = LowNode()
    while rclpy.ok():
        rclpy.spin_once(node)
        if node.low_status is not None:
            break
    low_status = node.low_status

    node.destroy_node()
    return low_status
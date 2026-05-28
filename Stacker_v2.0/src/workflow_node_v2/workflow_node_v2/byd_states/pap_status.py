import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, QoSReliabilityPolicy
from std_msgs.msg import Bool

class PapNode(Node):
    def __init__(self):
        super().__init__('pallet_already_present_node')
        qos_settings = QoSProfile(depth=10)
        qos_settings.reliability = QoSReliabilityPolicy.BEST_EFFORT
        
        self.pose_sub = self.create_subscription(Bool, '/pap_field_status', self.pap_callback, qos_settings)
        self.pap_status=False

    def pap_callback(self, msg):
        self.pap_status = msg.data

def get_pap_status():
    node = PapNode()
    while rclpy.ok():
        rclpy.spin_once(node)
        if node.pap_status is not None:
            break
    pap_status = node.pap_status

    node.destroy_node()
    return pap_status
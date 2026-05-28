import rclpy
from rclpy.node import Node
from geometry_msgs.msg import PoseWithCovarianceStamped, Vector3
import numpy as np

class UncertaintyCalculator(Node):
    def __init__(self):
        super().__init__('uncertainty_calculator')

        self.publisher_uncertainty = self.create_publisher(Vector3, 'uncertainty', 10)

        self.subscription = self.create_subscription(
            PoseWithCovarianceStamped,
            'amcl_pose',
            self.listener_callback,
            10)

    def listener_callback(self, msg):
        covariance_matrix = np.array(msg.pose.covariance).reshape((6,6))

        position_uncertainty_x = np.sqrt(covariance_matrix[0,0])
        position_uncertainty_y = np.sqrt(covariance_matrix[1,1])
        orientation_uncertainty = np.sqrt(covariance_matrix[5,5])

        combined_position_uncertainty = np.sqrt(position_uncertainty_x**2 + position_uncertainty_y**2)

        uncertainty_msg = Vector3()
        uncertainty_msg.x = combined_position_uncertainty
        uncertainty_msg.y = orientation_uncertainty
        uncertainty_msg.z = 0.0  # Not used

        self.publisher_uncertainty.publish(uncertainty_msg)

def main(args=None):
    rclpy.init(args=args)

    node = UncertaintyCalculator()

    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()

if __name__ == '__main__':
    main()

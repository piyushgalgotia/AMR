import rclpy
from rclpy.node import Node
from ackermann_msgs.msg import AckermannDriveStamped
from std_msgs.msg import Float64

class StackerController(Node):

    def __init__(self):
        super().__init__('stacker_controller')

        self.wheel_radius = 0.15

        self.traction_pub = self.create_publisher(
            Float64,
            '/traction_joint_controller/commands',
            10
        )

        self.steering_pub = self.create_publisher(
            Float64,
            '/steering_joint_controller/commands',
            10
        )

        self.sub = self.create_subscription(
            AckermannDriveStamped,
            '/cmd_ackermann',
            self.cmd_callback,
            10
        )

    def cmd_callback(self, msg):
        speed = msg.drive.speed          # m/s
        steering = msg.drive.steering_angle

        wheel_speed = speed / self.wheel_radius  # rad/s

        traction_msg = Float64()
        traction_msg.data = wheel_speed

        steering_msg = Float64()
        steering_msg.data = steering

        self.traction_pub.publish(traction_msg)
        self.steering_pub.publish(steering_msg)


def main():
    rclpy.init()
    node = StackerController()
    rclpy.spin(node)
    rclpy.shutdown()

if __name__ == '__main__':
    main()

import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Twist
import math

class TurnRightNode(Node):
    def __init__(self):
        super().__init__('turn_right_node')
        self.publisher_ = self.create_publisher(Twist, 'cmd_vel', 10)
        timer_period = 0.1  # seconds
        self.timer = self.create_timer(timer_period, self.timer_callback)
        self.start_time_ = self.get_clock().now().nanoseconds / 1e9
        self.is_published_ = False

    def timer_callback(self):
        now = self.get_clock().now().nanoseconds / 1e9
        if now - self.start_time_ < 10:
            msg = Twist()
            msg.linear.x = -0.1
            msg.angular.z = math.pi / 20
            self.publisher_.publish(msg)
            self.get_logger().info("Publishing: %f, %f" % (msg.linear.x, msg.angular.z))
        elif not self.is_published_:
            msg = Twist() # stop moving
            self.publisher_.publish(msg)
            self.is_published_ = True
            self.get_logger().info("10 seconds passed, stop moving")

def main(args=None):
    rclpy.init(args=args)
    turn_right_node = TurnRightNode()
    rclpy.spin(turn_right_node)

    turn_right_node.destroy_node()
    rclpy.shutdown()

if __name__ == '__main__':
    main()

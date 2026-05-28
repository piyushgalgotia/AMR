import rclpy
from rclpy.node import Node

from std_msgs.msg import String
from rclpy.qos import QoSProfile, QoSHistoryPolicy, QoSReliabilityPolicy, QoSDurabilityPolicy
from geometry_msgs.msg import PoseStamped
import socket


class MinimalSubscriber(Node):

    def __init__(self):
        super().__init__('minimal_subscriber')
        qos_profile = QoSProfile(
            history=QoSHistoryPolicy.KEEP_LAST,
            depth=10,
            reliability=QoSReliabilityPolicy.BEST_EFFORT,
            durability=QoSDurabilityPolicy.VOLATILE)
        self.subscription = self.create_subscription(
            PoseStamped,
            '/current_pose',
            self.listener_callback,
            qos_profile=qos_profile)
        self.subscription  # prevent unused variable warning

    def listener_callback(self, msg: PoseStamped):
        server_host = '192.168.0.52'  # Replace with your server's IP address
        server_port = 65433
        current_pose = msg.pose
        st=str(current_pose.position.x)+" "+str(current_pose.position.y)+" "+str(current_pose.orientation.z)+" "+str(current_pose.orientation.w)
        try:
            with socket.socket(socket.AF_INET, socket.SOCK_STREAM) as s:
                s.connect((server_host, server_port))

                # Send "Task started" and wait for acknowledgment
                s.sendall(st.encode())
                data = s.recv(1024).decode()
                # print(f"Received: {st}")
        except Exception as e:
            print(e)        

        self.get_logger().info('I heard: "%s"' % st)


def main(args=None):
    rclpy.init(args=args)

    minimal_subscriber = MinimalSubscriber()

    rclpy.spin(minimal_subscriber)

    # Destroy the node explicitly
    # (optional - otherwise it will be done automatically
    # when the garbage collector destroys the node object)
    minimal_subscriber.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
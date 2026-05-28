from std_msgs.msg import String
from rclpy.node import Node
from geometry_msgs.msg import Twist


class SafetyPublisher(Node):
    def __init__(self):
        super().__init__('Task_allocator')
        self.get_logger().info("==== Initializing Safety Publisher ====")
        self.publisher_ = self.create_publisher(String, '/byd/safety', 10)
        self.safety_switch_publisher = self.create_publisher(String, '/byd/safety', 10)

        self.cmd_vel_pub = self.create_publisher(Twist, '/cmd_vel', 10)
        self.task_publisher = self.create_publisher(String, '/byd/current_task', 10)
        self.state_publisher = self.create_publisher(String, '/byd/status', 10)
        self.get_logger().info("==== Safety Publisher Ready ====")


    def normal_field(self):
        i=0
        msg = String()
        msg.data = 'normal'
        while i<=100:
            self.publisher_.publish(msg)
            # print(msg.data)
            i+=1
        

    def pickdrop_field(self):
        i=0
        msg = String()
        msg.data = 'pickdrop'
        while i<=100:
            self.publisher_.publish(msg)
            i+=1
import rclpy
from rclpy.node import Node
from example_interfaces.srv import Command
import argparse

class CanServiceClient(Node):
    def __init__(self):
        super().__init__('can_service_client')
        self.client = self.create_client(Command, 'send_command')

    def send_request(self, command):
        if not self.client.wait_for_service(timeout_sec=1.0):
            self.get_logger().error('Service is not available')
            return

        request = Command.Request()
        request.command = command

        future = self.client.call_async(request)
        rclpy.spin_until_future_complete(self, future)

        if future.result() is not None:
            response = future.result()
            if response.success:
                self.get_logger().info(f"Success: {response.message}")
            else:
                self.get_logger().error(f"Error: {response.message}")
        else:
            self.get_logger().error('Service call failed')

def main(args=None):
    parser = argparse.ArgumentParser(description='Send up or down command to the CAN service.')
    parser.add_argument('command', type=str, choices=['up', 'down'], help='The command to send (up or down)')
    args = parser.parse_args()

    # Remove ROS-specific arguments from command line arguments
    ros_args = rclpy.utilities.remove_ros_args(args=args.command)
    
    rclpy.init(args=ros_args)

    can_service_client = CanServiceClient()
    can_service_client.send_request(args.command)

    can_service_client.destroy_node()
    rclpy.shutdown()

if __name__ == '__main__':
    main()

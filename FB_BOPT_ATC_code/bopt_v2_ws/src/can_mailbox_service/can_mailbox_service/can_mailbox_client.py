import sys
import rclpy
from rclpy.node import Node
from example_interfaces.srv import CANMailbox

class CANMailboxClient(Node):

    def __init__(self):
        super().__init__('can_mailbox_client')
        self.cli = self.create_client(CANMailbox, 'can_mailbox_service')
        while not self.cli.wait_for_service(timeout_sec=1.0):
            self.get_logger().info('Waiting for the can_mailbox_service to become available...')
        self.req = CANMailbox.Request()

    def send_request(self, mailbox_id):
        self.req.mailbox_id = mailbox_id
        future = self.cli.call_async(self.req)
        rclpy.spin_until_future_complete(self, future)
        if future.result() is not None:
            return future.result().mailbox_data
        else:
            return None

def main(args=None):
    rclpy.init(args=args)

    can_mailbox_client = CANMailboxClient()
    mailbox_id = sys.argv[1] if len(sys.argv) > 1 else 'default_mailbox_id'
    mailbox_data = can_mailbox_client.send_request(mailbox_id)

    if mailbox_data:
        print(f"Received mailbox data for '{mailbox_id}': {mailbox_data}")
    else:
        print('No response received.')

    can_mailbox_client.destroy_node()
    rclpy.shutdown()

if __name__ == '__main__':
    main()

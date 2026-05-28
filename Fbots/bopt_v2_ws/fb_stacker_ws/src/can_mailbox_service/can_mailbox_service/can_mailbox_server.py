import time
import rclpy
import can
from rclpy.node import Node
from example_interfaces.srv import CANMailbox

class CANMailboxServer(Node):

    def __init__(self):
        super().__init__('can_mailbox_server')
        self.srv = self.create_service(CANMailbox, 'can_mailbox_service', self.handle_request)
        self.can_interface = 'can1'  # Replace with your CAN interface
        self.bus = can.interface.Bus(channel=self.can_interface, bustype='socketcan')

    def handle_request(self, request, response):
        self.get_logger().info(f'Received request for mailbox_id: {request.mailbox_id}')
        mailbox_data = self.read_mailbox_data(request.mailbox_id)
        response.mailbox_data = mailbox_data
        return response

    def read_mailbox_data(self, mailbox_id):
        # Implement your specific CAN mailbox reading logic here
        # This is a simple example that doesn't actually read from a CAN mailbox
        # Replace it with your actual CAN mailbox reading code
        # message = self.bus.recv()
        # print(message)
        # if str(message.arbitration_id) == str(mailbox_id):

        #     mailbox_data = message.data
        #     return mailbox_data
        # else:
        #     return ['No mailbox of id:' + mailbox_id]
        
        mailbox_data = []
        read_duration = 1  # Duration in seconds to read CAN messages
        start_time = time.time()

        while time.time() - start_time < read_duration:
            msg = self.bus.recv(0.1)  # Timeout in seconds
            if msg is not None:
                # Filter messages by mailbox_id (arbitration_id in this example)
                if msg.arbitration_id == int(mailbox_id, 16):
                    data_str = " ".join([f"{byte:02X}" for byte in msg.data])
                    mailbox_data.append(f"ID: {msg.arbitration_id:03X}, Data: {data_str}")

        if not mailbox_data:
            self.get_logger().warning(f"No messages received for mailbox_id: {mailbox_id}")

        return mailbox_data


def main(args=None):
    rclpy.init(args=args)
    can_mailbox_server = CANMailboxServer()
    rclpy.spin(can_mailbox_server)

    can_mailbox_server.destroy_node()
    rclpy.shutdown()

if __name__ == '__main__':
    main()

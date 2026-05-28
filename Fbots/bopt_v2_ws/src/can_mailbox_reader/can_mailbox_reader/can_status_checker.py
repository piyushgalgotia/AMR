import rclpy
from rclpy.node import Node
from std_msgs.msg import String
import can
import time

class CANReader(Node):
    def __init__(self):
        super().__init__('can_reader')
        self.publisher = self.create_publisher(String, '/byd/can_status', 10)

        # Specify the set of required CAN IDs
        self.required_ids = {0x183, 0x194, 0x203, 0x212,0x214,0x220,0x240,0x294,0x714,0x715,0x726}

        # Connect to CAN bus
        self.bus = can.interface.Bus(channel='can1', bustype='socketcan')

        # Call check_ids in a loop
        self.timer = self.create_timer(1.0, self.check_ids)  # Check every second

    def check_ids(self):
        # Create a set to store the ids we receive
        received_ids = set()
        
        start_time = time.time()
        while time.time() - start_time < 1.0:
            message = self.bus.recv()  # Timeout after 1 second
            if message is None:
                break
            received_ids.add(message.arbitration_id)
        notworkinglist=[]
        # Check if we received all required ids
        print(received_ids)
        if received_ids >= self.required_ids:
            # print("All CAN IDs are available")
            self.publisher.publish(String(data="All CAN IDs are available"))
        else:
            missing_ids = self.required_ids - received_ids
            # print(self.required_ids)
            # print(received_ids)
            # for id in missing_ids:
            #     print(hex(id))
            if 0x183 in missing_ids:
                notworkinglist.append("Odot")
            if (0x212 or 0x214) in missing_ids:
                notworkinglist.append("Motor controller")
            if (0x220 or 0x240) in missing_ids:
                notworkinglist.append("Traction")
            if (0x194 or 0x294) in missing_ids:
                notworkinglist.append("Steering")
            if 0x203 in missing_ids:
                notworkinglist.append("Safety")
            # print(notworkinglist)
            self.publisher.publish(String(data="These functions are not working: " + ', '.join(str(id) for id in notworkinglist)))

def main(args=None):
    rclpy.init(args=args)
    can_reader = CANReader()
    rclpy.spin(can_reader)

    # Destroy the node explicitly
    can_reader.destroy_node()
    rclpy.shutdown()

if __name__ == '__main__':
    main()

import rclpy
from rclpy.node import Node
from rclpy.executors import MultiThreadedExecutor
from example_interfaces.srv import Command
import can

class LiftServiceServer(Node):
    def __init__(self):
        super().__init__('lift_service_server')
        self.service = self.create_service(Command, 'send_command', self.send_command_callback)

    def send_command_callback(self, request, response):
        try:
            can_interface = 'can1'
            bus = can.interface.Bus(channel=can_interface, bustype='socketcan')

            if request.command.lower() == 'up':
                msg = can.Message(arbitration_id=0x209, data=[0x01, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00],is_extended_id=False)
            elif request.command.lower() == 'down':
                msg = can.Message(arbitration_id=0x209, data=[0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x01, 0x00],is_extended_id=False)
            else:
                response.success = False
                response.message = f"Invalid command '{request.command}'"
                return response

            # msg = can.Message(arbitration_id=can_id, data=[0x00], is_extended_id=False)
            bus.send(msg)
            response.success = True
            response.message = f"Command '{request.command}' sent on {can_interface}"
        except Exception as e:
            response.success = False
            response.message = str(e)

        return response

def main(args=None):
    rclpy.init(args=args)
    lift_service_server = LiftServiceServer()
    executor = MultiThreadedExecutor()
    rclpy.spin(lift_service_server, executor=executor)
    lift_service_server.destroy_node()
    rclpy.shutdown()

if __name__ == '__main__':
    main()

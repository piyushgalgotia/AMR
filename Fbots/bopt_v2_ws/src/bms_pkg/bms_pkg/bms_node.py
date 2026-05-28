# import rclpy
# from rclpy.node import Node
# from std_msgs.msg import String
# import can
# import struct
# import subprocess


# class BMSPublisher(Node):
#     def __init__(self):
#         super().__init__('bms_node')
#         self.publisher_ = self.create_publisher(String, 'bms', 10)
#         self.get_logger().info("BMS Publisher Node has started.")

#         try:
#             self.bus = can.interface.Bus(channel='can1', bustype='socketcan', bitrate=250000)
#             subprocess.run("cansend can1 000#0100", shell=True)
#             self.get_logger().info("Listening for CAN messages...")
#         except can.CanError as e:
#             self.get_logger().error(f"CAN bus error: {e}")
#             return

#         # Create a timer to read CAN messages
#         self.timer = self.create_timer(0.1, self.read_can_messages)
#         self.timer = self.create_timer(56, self.__send_can)

#     def read_can_messages(self):
#         try:
#             message = self.bus.recv(timeout=0.1)
#             if not message:
#                 return
#             if message.arbitration_id == 0x2AA:
#                 data = message.data
#                 battery_percentage = data[0]
#                 battery_health = data[7]
#                 msg = f"Battery percentage = {battery_percentage}%, Battery health status = {battery_health}%"
#                 self.publisher_.publish(String(data=msg))
#                 self.get_logger().info(msg)

#             if message.arbitration_id == 0x3AA:
#                 data = message.data
#                 current_raw = (data[1] << 8) | data[0]
#                 battery_current = struct.unpack('h', current_raw.to_bytes(2, 'little'))[0]

#                 voltage_raw = (data[3] << 8) | data[2]
#                 battery_voltage = struct.unpack('h', voltage_raw.to_bytes(2, 'little'))[0]

#                 msg = f"Battery current = {battery_current:.2f} A, Battery voltage = {battery_voltage:.2f} V"
#                 self.publisher_.publish(String(data=msg))
#                 self.get_logger().info(msg)
#         except Exception as e:
#             self.get_logger().error(f"Error reading CAN messages: {e}")

#     def __send_can(self):
#         subprocess.run("cansend can1 000#0100", shell=True)

#     def destroy_node(self):
#         self.bus.shutdown()
#         super().destroy_node()


# def main(args=None):
#     rclpy.init(args=args)
#     node = BMSPublisher()
#     try:
#         rclpy.spin(node)
#     except KeyboardInterrupt:
#         node.get_logger().info("Shutting down BMS Publisher Node...")
#     finally:
#         node.destroy_node()
#         rclpy.shutdown()


import rclpy
from rclpy.node import Node
from std_msgs.msg import String
import can
import struct
import subprocess


class BMSPublisher(Node):
    def __init__(self):
        super().__init__('bms_node')
        self.publisher_ = self.create_publisher(String, 'bms', 10)
        self.get_logger().info("BMS Publisher Node has started.")

        # Initialize storage for CAN data
        self.battery_percentage = None
        self.battery_health = None
        self.battery_current = None
        self.battery_voltage = None

        try:
            self.bus = can.interface.Bus(channel='can1', bustype='socketcan', bitrate=250000)
            subprocess.run("cansend can1 000#0100", shell=True)
            self.get_logger().info("Listening for CAN messages...")
        except can.CanError as e:
            self.get_logger().error(f"CAN bus error: {e}")
            return

        # Timer to frequently check for incoming CAN messages
        self.timer = self.create_timer(0.1, self.read_can_messages)
        # Timer to publish the combined message every 0.5 seconds
        self.publish_timer = self.create_timer(0.5, self.publish_combined)

    def read_can_messages(self):
        try:
            # Use a loop to process all available messages without blocking
            while True:
                message = self.bus.recv(timeout=0.0)  # non-blocking read
                if not message:
                    break
                if message.arbitration_id == 0x2AA:
                    data = message.data
                    self.battery_percentage = data[0]
                    self.battery_health = data[7]
                elif message.arbitration_id == 0x3AA:
                    data = message.data
                    # Convert two bytes into a signed short for current
                    current_raw = (data[1] << 8) | data[0]
                    self.battery_current = struct.unpack('h', current_raw.to_bytes(2, 'little'))[0]
                    # Convert two bytes into a signed short for voltage
                    voltage_raw = (data[3] << 8) | data[2]
                    self.battery_voltage = struct.unpack('h', voltage_raw.to_bytes(2, 'little'))[0]
        except Exception as e:
            self.get_logger().error(f"Error reading CAN messages: {e}")

    def publish_combined(self):
        # Only publish if we have received both groups of data
        if None not in (self.battery_percentage, self.battery_health, 
                        self.battery_current, self.battery_voltage):
            msg = (
                f"Battery percentage = {self.battery_percentage}%, "
                f"Battery health status = {self.battery_health}%, "
                f"Battery current = {self.battery_current:.2f} A, "
                f"Battery voltage = {self.battery_voltage:.2f} V"
            )
            self.publisher_.publish(String(data=msg))
            self.get_logger().info(msg)

    def __send_can(self):
        subprocess.run("cansend can1 000#0100", shell=True)

    def destroy_node(self):
        self.bus.shutdown()
        super().destroy_node()


def main(args=None):
    rclpy.init(args=args)
    node = BMSPublisher()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        node.get_logger().info("Shutting down BMS Publisher Node...")
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()

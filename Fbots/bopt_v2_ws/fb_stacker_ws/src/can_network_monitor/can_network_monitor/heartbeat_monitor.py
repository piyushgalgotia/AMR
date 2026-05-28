import can
import subprocess
import rclpy
from rclpy.node import Node
from rclpy.time import Time
from rclpy.duration import Duration
import os

class CANHeartbeatMonitor(Node):
    def __init__(self):
        super().__init__('can_heartbeat_monitor')
        self.declare_parameter('heartbeat_timeout', 0.1)  # Timeout in seconds
        self.heartbeat_timeout = Duration(seconds=self.get_parameter('heartbeat_timeout').value)

        self.last_heartbeat_time = None
        self.bus = can.interface.Bus(channel='can1', bustype='socketcan')
        self.create_timer(0.1, self.check_heartbeat)  # Timer to check for heartbeat
        import getpass
        print("Running as:", getpass.getuser())

    def check_heartbeat(self):
        message = self.bus.recv(timeout=0.05)  # Non-blocking read
        # print(message)
        if message is not None:# and message.arbitration_id == 0x714:
            # Update the last heartbeat time on receiving a heartbeat
            self.last_heartbeat_time = self.get_clock().now()
        else:
            print(self.last_heartbeat_time is not None and
               self.get_clock().now() - self.last_heartbeat_time > self.heartbeat_timeout)
            # If message is None or ID is not a heartbeat, check for timeout
            if (self.last_heartbeat_time is not None and
               self.get_clock().now() - self.last_heartbeat_time > self.heartbeat_timeout):
                self.get_logger().warn('Heartbeat timeout, resetting CAN network...')
                self.reset_can_network()
            if (self.last_heartbeat_time is None):
                self.get_logger().warn('Heartbeat not recieved...')
                self.reset_can_network()

    def reset_can_network(self):
        # Run the script to reset the CAN network
        print('resetting')

        subprocess.run(['/usr/bin/sudo', '/home/lenovo/bopt_ws/startup_scripts/can1_init.sh'])
        self.last_heartbeat_time = self.get_clock().now()  # Reset the heartbeat timer

def main(args=None):
    rclpy.init(args=args)
    can_heartbeat_monitor = CANHeartbeatMonitor()
    rclpy.spin(can_heartbeat_monitor)
    can_heartbeat_monitor.destroy_node()
    rclpy.shutdown()

if __name__ == '__main__':
    main()

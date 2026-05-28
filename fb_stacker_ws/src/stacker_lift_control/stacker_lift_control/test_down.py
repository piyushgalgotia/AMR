import rclpy
from rclpy.node import Node
from std_msgs.msg import Bool
from rcl_interfaces.msg import SetParametersResult  # Fixed import
import can
class PWMPublisher(Node):
    def __init__(self):
        super().__init__('pwm_publisher')
        # Parameters (configurable via ros2 param set)
        self.CAN_INTERFACE = 'can0'
        self.CAN_BITRATE = 250000
        self.COMMAND_CAN_ID = 0x209
        self.declare_parameter('freq', 30.0)
        self.declare_parameter('duty', 0.7)
        
        self.freq = self.get_parameter('freq').value
        self.duty = self.get_parameter('duty').value
        self.i = 0
        self.period = 1.0 / self.freq
        self.t_high = self.period * self.duty
        self.t_low = self.period * (1 - self.duty)
        
        self.subscriber = self.create_subscription(
            Bool, 'lift_down_test', self.lift_callback, 10)
        
        self.state = False
        self.enable_pwm = False
        self.last_toggle_time = self.get_clock().now()
        
        self.timer = self.create_timer(self.period, self.toggle)
        
        # Add parameter callback
        self.add_on_set_parameters_callback(self.set_parameters)
                # connect to CAN
        try:
            self.can_bus = can.interface.Bus(channel=self.CAN_INTERFACE, bustype='socketcan', bitrate=self.CAN_BITRATE)
            self.get_logger().info(f'CAN bus initialized: {self.CAN_INTERFACE}@{self.CAN_BITRATE}')
        except Exception as e:
            self.get_logger().error(f'CAN init failed: {e}')
            rclpy.shutdown()
            return
        self.get_logger().info(f'PWM: {self.freq}Hz, {self.duty*100:.0f}% duty')

    def lift_callback(self, msg):
        prev = self.enable_pwm
        self.enable_pwm = msg.data
        if self.enable_pwm and not prev:
            self.last_toggle_time = self.get_clock().now()
            self.get_logger().info('PWM enabled')
        elif not self.enable_pwm and prev:
            self.get_logger().info('PWM disabled')

    def toggle(self):
        if not self.enable_pwm:
            
            if self.i ==0:
                self.send_command("STOP")
            self.i = 1
            return
        self.i =0
        now = self.get_clock().now()
        elapsed = (now - self.last_toggle_time).nanoseconds / 1e9
        
        if (self.state and elapsed >= self.t_high) or \
           (not self.state and elapsed >= self.t_low):
            self.state = not self.state
            
            if self.state :
                self.send_command("DOWN")
            else: 
                self.send_command("STOP")
            self.last_toggle_time = now

    def send_command(self, cmd: str):
        """
        If use_velocity_control is True and speed_norm provided (0..1),
        encode speed into CAN message (byte layout must be supported by your motor firmware).
        If speed_norm is None or use_velocity_control False, send UP/DOWN/STOP as before.
        WARNING: Ensure your actuator understands the message format below before turning on velocity mode.
        """
        # default legacy commands
        if cmd == 'DOWN':
            data = [0x00,0x00,0x00,0x00,0x00,0x00,0x01,0x00]
        else:
            data = [0x00,0x00,0x01,0x00,0x00,0x00,0x00,0x00]

        try:
            self.can_bus.send(can.Message(arbitration_id=self.COMMAND_CAN_ID, data=data, is_extended_id=False))
        except Exception as e:
            self.get_logger().error(f'CAN TX error: {e}')

    def set_parameters(self, params):
        for param in params:
            if param.name == 'freq':
                self.freq = param.value
                self.period = 1.0 / self.freq
                self.t_high = self.period * self.duty
                self.t_low = self.period * (1 - self.duty)
            elif param.name == 'duty':
                self.duty = param.value
                self.t_high = self.period * self.duty
                self.t_low = self.period * (1 - self.duty)
        self.get_logger().info(f'Params updated: {self.freq}Hz, {self.duty*100:.0f}%')
        return SetParametersResult(successful=True)

    def destroy_node(self):
        self.timer.destroy()
        super().destroy_node()

def main(args=None):
    rclpy.init(args=args)
    node = PWMPublisher()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    node.destroy_node()
    rclpy.shutdown()

if __name__ == '__main__':
    main()

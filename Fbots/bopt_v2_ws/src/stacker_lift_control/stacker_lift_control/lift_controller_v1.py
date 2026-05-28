#!/usr/bin/env python3
import rclpy
from rclpy.node import Node
from example_interfaces.srv import SetHeight
from std_msgs.msg import Float32
import can
import time
# ---------- Subscription for real-time encoder height ----------
from rclpy.qos import QoSProfile, ReliabilityPolicy

class LiftController(Node):
    def __init__(self):
        super().__init__('lift_controller')

        # ---------- constants ----------
        self.MAX_HEIGHT = 1.56  # meters
        self.MIN_HEIGHT = 0.0
        self.STOP_EARLY_MARGIN = 0.02   # 2 cm early stop
        # CAN config
        self.CAN_INTERFACE = 'can0'
        self.CAN_BITRATE = 250_000
        self.COMMAND_CAN_ID = 0x209

        # ---------- state ----------
        self.current_height = 0.0           # real encoder height
        self.target_height = None           # target set from client
        self.direction = None               # 'UP' or 'DOWN'
        self.is_moving = False

        # ---------- CAN ----------
        try:
            self.can_bus = can.Bus(
                channel=self.CAN_INTERFACE,
                interface='socketcan',
                bitrate=self.CAN_BITRATE
            )
            self.get_logger().info(f'CAN bus initialized on {self.CAN_INTERFACE}')
        except Exception as e:
            self.get_logger().error(f'Failed to initialize CAN bus: {e}')
            rclpy.shutdown()
            return

        # ---------- ROS service ----------
        self.service = self.create_service(
            SetHeight, '/set_lift_height', self.set_height_callback
        )



        qos = QoSProfile(depth=10)
        qos.reliability = ReliabilityPolicy.BEST_EFFORT

        self.height_sub = self.create_subscription(
            Float32,
            '/fork_height',
            self.height_callback,
            qos
        )


        # 50 ms feedback-control timer
        self.feedback_timer = self.create_timer(0.05, self.feedback_update)


    # ================================================================ #
    #                       ENCODER FEEDBACK                            #
    # ================================================================ #
    def height_callback(self, msg):
        """Update real-time fork height from encoder."""
        self.current_height = float(msg.data)
    # ================================================================ #
    #                           SERVICE CALL                           #
    # ================================================================ #
    def set_height_callback(self, request, response):
        h = request.height

        if not (self.MIN_HEIGHT <= h <= self.MAX_HEIGHT):
            response.success = False
            response.message = f"Invalid height {h:.3f}, allowed range {self.MIN_HEIGHT}-{self.MAX_HEIGHT}"
            return response

        # Preempt existing motion
        if self.is_moving:
            self.send_command("STOP")
            self.is_moving = False
            time.sleep(0.1)

        # If already at target
        if abs(h - self.current_height) < 0.01:
            response.success = True
            response.message = f"Already at {h:.3f} m"
            return response

        # Decide direction
        if h > self.current_height:
            self.direction = "UP"
        else:
            self.direction = "DOWN"

        self.target_height = h
        self.is_moving = True

        self.get_logger().info(f"Moving {self.direction} from {self.current_height:.3f} to {h:.3f}")

        self.send_command(self.direction)

        response.success = True
        response.message = f"Started moving {self.direction.lower()} to {h:.3f} m"
        return response

    # ================================================================ #
    #                      FEEDBACK-BASED CONTROL                       #
    # ================================================================ #
    def feedback_update(self):
        """Runs every 50ms. Stops lift when encoder reaches target."""
        if not self.is_moving or self.target_height is None:
            return

        h = self.current_height
        t = self.target_height

        # Reached target (UP)
        if self.direction == "UP" and h >= (t - self.STOP_EARLY_MARGIN):
            self._stop_at_target()

        # Reached target (DOWN)
        elif self.direction == "DOWN" and h <= (t + self.STOP_EARLY_MARGIN):
            self._stop_at_target()

        # Safety: stop if encoder freezes or invalid value
        if h < -0.1 or h > self.MAX_HEIGHT + 0.1:
            self.get_logger().error("!! Encoder abnormal value, STOPPING for safety !!")
            self.send_command("STOP")
            self.is_moving = False

    # ================================================================ #
    #                         STOP MOTION                              #
    # ================================================================ #
    def _stop_at_target(self):
        """Stops the lift safely when encoder target is reached."""
        self.send_command("STOP")
        self.is_moving = False

        # Snap to exact target
        self.current_height = self.target_height

        self.get_logger().info(f"Reached {self.current_height:.3f} m")

    # ================================================================ #
    #                          CAN COMMANDS                            #
    # ================================================================ #
    def send_command(self, cmd: str):
        if cmd == "UP":
            data = [0x01,0x00,0x00,0x00,0x00,0x00,0x00,0x00]
        elif cmd == "DOWN":
            data = [0x00,0x00,0x00,0x00,0x00,0x00,0x01,0x00]
        elif cmd == "STOP":
            data = [0x00,0x00,0x01,0x00,0x00,0x00,0x00,0x00]
        else:
            self.get_logger().error(f"Invalid cmd: {cmd}")
            return

        try:
            self.can_bus.send(can.Message(
                arbitration_id=self.COMMAND_CAN_ID,
                data=data,
                is_extended_id=False
            ))
        except Exception as e:
            self.get_logger().error(f"CAN TX error: {e}")

    # ================================================================ #
    #                               MAIN                               #
    # ================================================================ #
def main(args=None):
    rclpy.init(args=args)
    node = LiftController()

    try:
        rclpy.spin(node)
    finally:
        node.send_command("STOP")
        if hasattr(node, 'can_bus'):
            try:
                node.can_bus.shutdown()
            except:
                pass
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()

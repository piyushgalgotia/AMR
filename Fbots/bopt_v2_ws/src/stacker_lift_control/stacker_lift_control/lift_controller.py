#!/usr/bin/env python3
import rclpy
from rclpy.node import Node
from example_interfaces.srv import SetHeight
import can
import time

LIMIT_EPS = 1e-6  # Tolerance for comparing 0.0 / MAX height


class LiftController(Node):
    def __init__(self):
        super().__init__('lift_controller')

        # ---------- constants ----------
        self.MAX_HEIGHT = 1.56  # m

        # Timed motion profile (full stroke times)
        self.UP_FULL_TRAVEL_SEC = 9.0
        self.DOWN_FULL_TRAVEL_SEC = 11.0

        # Derive nominal speeds (m/s)
        self.UP_RATE_MPS = self.MAX_HEIGHT / self.UP_FULL_TRAVEL_SEC
        self.DOWN_RATE_MPS = self.MAX_HEIGHT / self.DOWN_FULL_TRAVEL_SEC

        # Optional early-stop bias (sec) for mid-span targets.
        # Keep at 0.0 unless you observe overshoot; then tune small values (e.g., 0.05–0.20).
        self.UP_STOP_EARLY_SEC = 0.2
        self.DOWN_STOP_EARLY_SEC = 0.2
        # self.BIAS_MIN_MARGIN_SEC = 0.20        # require at least this much time left after bias

        # CAN config
        self.CAN_INTERFACE = 'can0'
        self.CAN_BITRATE = 250_000
        self.COMMAND_CAN_ID = 0x209

        # ---------- state ----------
        self.current_height = 0.0
        self.last_set_height = 0.0

        # Motion bookkeeping
        self.is_moving = False
        self.direction = None           # 'UP' | 'DOWN' | None
        self.motion_timer = None        # rclpy Timer
        self.motion_start_time = None   # time.monotonic()
        self.motion_start_height = None
        self.motion_target_height = None
        self.motion_duration_sec = None
        self.motion_stop_required = True

        # ---------- CAN ----------
        try:
            self.can_bus = can.interface.Bus(
                channel=self.CAN_INTERFACE,
                bustype='socketcan',
                bitrate=self.CAN_BITRATE
            )
            self.get_logger().info(f'CAN bus initialised on {self.CAN_INTERFACE}')
        except Exception as e:
            self.get_logger().error(f'Failed to initialise CAN bus: {e}')
            rclpy.shutdown()
            return

        # ---------- ROS service ----------
        self.service = self.create_service(
            SetHeight, '/set_lift_height', self.set_height_callback
        )

        # Drive to bottom once at startup (limit switch stops it).
        # We assume we start near bottom; if not, this will home it.
        self.send_command('DOWN')
        self.get_logger().info('Lift controller started. Homing DOWN to 0 m.')
        # Optionally, you could start a one-shot timer of DOWN_FULL_TRAVEL_SEC to set current_height=0.

    # ---------------------------------------------------------------- #
    #                        SERVICE CALLBACK                           #
    # ---------------------------------------------------------------- #
    def set_height_callback(self, request, response):
        target_height = request.height
        prev_set_height = self.last_set_height

        if not 0.0 <= target_height <= self.MAX_HEIGHT:
            response.success = False
            response.message = (
                f'Invalid height {target_height:.3f} m '
                f'(allowed 0–{self.MAX_HEIGHT:.3f} m)'
            )
            return response

        # If something is already moving, preempt it:
        if self.is_moving:
            self._preempt_current_motion('New request preempts current motion')

        self.get_logger().info(
            f'Command: move to {target_height:.3f} m '
            f'(current {self.current_height:.3f} m)'
        )

        height_delta = abs(target_height - self.current_height)
        if height_delta < 1e-6:
            response.success = True
            response.message = (
                f'Already at target height {target_height:.3f} m '
                f'(previous set {prev_set_height:.3f} m).'
            )
            self.last_set_height = target_height
            return response

        direction = 'UP' if target_height > self.current_height else 'DOWN'
        stop_required = not self._is_limit_target(target_height)

        if direction == 'UP':
            rate = self.UP_RATE_MPS
            full = self.UP_FULL_TRAVEL_SEC
            bias = self.UP_STOP_EARLY_SEC
        else:
            rate = self.DOWN_RATE_MPS
            full = self.DOWN_FULL_TRAVEL_SEC
            bias = self.DOWN_STOP_EARLY_SEC

        height_delta = abs(target_height - self.current_height)

        # Nominal time for this move, capped to full-stroke time
        nominal = min(full, height_delta / rate)

        # Apply bias only if the nominal time exceeds the bias
        duration = nominal - bias if nominal > bias else nominal


        if duration <= 0.0:
            # Trivial: treat as reached
            self.current_height = target_height
            response.success = True
            response.message = (
                f'No movement needed (duration≈0). '
                f'(previous set {prev_set_height:.3f} m)'
            )
            self.last_set_height = target_height
            return response

        # Start motion
        self._start_motion(direction, target_height, duration, stop_required)

        response.success = True
        response.message = (
            f'Moving {direction.lower()} for ~{duration:.2f}s to {target_height:.3f} m '
            f'(previous set {prev_set_height:.3f} m)'
        )
        self.last_set_height = target_height
        return response

    # ---------------------------------------------------------------- #
    #                      MOTION MANAGEMENT                            #
    # ---------------------------------------------------------------- #
    def _start_motion(self, direction: str, target_height: float,
                      duration_sec: float, stop_required: bool):
        self.direction = direction
        self.motion_start_time = time.monotonic()
        self.motion_start_height = self.current_height
        self.motion_target_height = target_height
        self.motion_duration_sec = duration_sec
        self.motion_stop_required = stop_required
        self.is_moving = True

        # Send direction command and arm a one-shot timer
        self.send_command(direction)
        self.motion_timer = self.create_timer(
            duration_sec, self._on_motion_done_timer
        )

        self.get_logger().info(
            f'Started motion {direction}: {self.motion_start_height:.3f}→'
            f'{target_height:.3f} m in ~{duration_sec:.2f}s '
            f'({"STOP" if stop_required else "limit switch"})'
        )

    def _on_motion_done_timer(self):
        # One-shot: cancel timer immediately
        if self.motion_timer is not None:
            self.motion_timer.cancel()
            self.motion_timer = None

        # Send STOP for mid-span targets; rely on limit switches at ends
        if self.motion_stop_required:
            self.send_command('STOP')
        else:
            self.get_logger().info('Limit target: not sending STOP (limit switch will stop).')

        # Commit final height to the requested target (or clamp to bounds)
        self.current_height = self._clamp_height(self.motion_target_height)

        self.get_logger().info(
            f'Target reached ({self.direction}). '
            f'New height {self.current_height:.3f} m.'
        )

        # Clear motion state
        self._clear_motion_state()

    def _preempt_current_motion(self, reason: str):
        """Stop current motion and update current_height based on elapsed time."""
        if not self.is_moving:
            return

        # Estimate traveled distance
        elapsed = max(0.0, time.monotonic() - (self.motion_start_time or time.monotonic()))
        if self.direction == 'UP':
            est = self.motion_start_height + self.UP_RATE_MPS * elapsed
        else:
            est = self.motion_start_height - self.DOWN_RATE_MPS * elapsed

        # Clamp within [0, MAX] and not beyond intended target
        if self.direction == 'UP':
            est = min(est, self.motion_target_height, self.MAX_HEIGHT)
        else:
            est = max(est, self.motion_target_height, 0.0)

        # Issue STOP (safe even if approaching limit)
        self.send_command('STOP')

        # Cancel running timer
        if self.motion_timer is not None:
            self.motion_timer.cancel()
            self.motion_timer = None

        self.current_height = self._clamp_height(est)
        self.get_logger().info(
            f'Preempted motion ({reason}). Estimated height now {self.current_height:.3f} m.'
        )
        self._clear_motion_state()

    def _clear_motion_state(self):
        self.is_moving = False
        self.direction = None
        self.motion_start_time = None
        self.motion_start_height = None
        self.motion_target_height = None
        self.motion_duration_sec = None
        self.motion_stop_required = True

    # ---------------------------------------------------------------- #
    #                        CAN  COMMAND TX                            #
    # ---------------------------------------------------------------- #
    def send_command(self, cmd: str):
        if cmd == 'UP':
            data = [0x01,0x00,0x00,0x00,0x00,0x00,0x00,0x00]
        elif cmd == 'DOWN':
            data = [0x00,0x00,0x00,0x00,0x00,0x00,0x01,0x00]
        elif cmd == 'STOP':
            data = [0x00,0x00,0x01,0x00,0x00,0x00,0x00,0x00]
        else:
            self.get_logger().error(f'Unknown command "{cmd}"')
            return

        try:
            self.can_bus.send(
                can.Message(
                    arbitration_id=self.COMMAND_CAN_ID,
                    data=data,
                    is_extended_id=False
                )
            )
            self.get_logger().info(f'Sent {cmd} command.')
        except can.CanError as e:
            self.get_logger().error(f'CAN TX error for {cmd}: {e}')
            # Abort motion if send failed
            if cmd in ('UP', 'DOWN'):
                self._preempt_current_motion(f'CAN error on {cmd}')

    # ---------------------------------------------------------------- #
    #                         helpers                                   #
    # ---------------------------------------------------------------- #
    def _is_limit_target(self, h: float) -> bool:
        return abs(h - 0.0) < LIMIT_EPS or abs(h - self.MAX_HEIGHT) < LIMIT_EPS

    def _clamp_height(self, h: float) -> float:
        return max(0.0, min(self.MAX_HEIGHT, h))


# -------------------------------------------------------------------- #
#                                 main                                 #
# -------------------------------------------------------------------- #
def main(args=None):
    rclpy.init(args=args)
    node = LiftController()

    try:
        rclpy.spin(node)
    finally:
        if hasattr(node, 'motion_timer') and node.motion_timer is not None:
            node.motion_timer.cancel()
        if hasattr(node, 'can_bus'):
            try:
                node.can_bus.shutdown()
            except Exception:
                pass
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()

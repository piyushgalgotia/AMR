#!/usr/bin/env python3
"""
Lift controller with:
 - encoder feedback (/fork_height) at ~100 Hz
 - adaptive early-stop based on measured velocity
 - optional PID-based velocity control (if hardware supports speed command)
 - always-on safety margin (hard stop if predicted stopping distance >= remaining)
"""
import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy
from std_msgs.msg import Float32
from example_interfaces.srv import SetHeight
import can
import time
from collections import deque

# -------------------------
# Tunable parameters
# -------------------------
DEFAULT_MAX_HEIGHT = 1.63  # meters
DEFAULT_MIN_HEIGHT = 0.0

# Encoder / feedback
VEL_SMOOTHING_ALPHA = 0.15  # EWMA smoothing for velocity (0..1) - higher = less smoothing
MIN_VEL_FOR_MARGIN = 0.001  # m/s below this treat as zero

# Adaptive margin / safety
DEFAULT_STOPPING_DELAY = 0.15  # seconds (empirical). Tune 0.10 - 0.25
SAFETY_EXTRA_MARGIN = 0.005    # 5 mm extra safety

# Control loop
CONTROL_RATE_HZ = 100  # ideally same as encoder update, but we use subscription trigger
CHECK_TIMER_PERIOD = 0.01  # 10 ms

# PID params (for velocity control)
DEFAULT_PID_P = 1.0
DEFAULT_PID_I = 0.0
DEFAULT_PID_D = 0.0
PID_OUTPUT_LIMIT = 1.0  # maximum normalized speed (0..1)

# Mode: Use velocity control (map PID -> speed byte) or only UP/DOWN/STOP
USE_VELOCITY_CONTROL = False   # Set True if your CAN actuator accepts speed/duty in the command
# If False, PID is used only to create a "soft target" where we decide to stop


class PID:
    """Simple discrete PID with anti-windup."""
    def __init__(self, p=1.0, i=0.0, d=0.0, out_min=-1.0, out_max=1.0):
        self.kp = p
        self.ki = i
        self.kd = d
        self.out_min = out_min
        self.out_max = out_max
        self._integral = 0.0
        self._last_err = None
        self._last_time = None

    def reset(self):
        self._integral = 0.0
        self._last_err = None
        self._last_time = None

    def step(self, err, now=None):
        if now is None:
            now = time.monotonic()
        dt = 0.0
        if self._last_time is not None:
            dt = now - self._last_time
        # Proportional
        p = self.kp * err
        # Integral
        if dt > 0:
            self._integral += err * dt
        i = self.ki * self._integral
        # Derivative
        d_val = 0.0
        if dt > 0 and self._last_err is not None:
            d_val = (err - self._last_err) / dt
        d = self.kd * d_val
        # Save
        self._last_err = err
        self._last_time = now
        out = p + i + d
        # Anti-windup: clamp output and back-calc integral if required
        if out > self.out_max:
            out = self.out_max
            # optional: reduce integral
        elif out < self.out_min:
            out = self.out_min
        return out


class LiftController(Node):
    def __init__(self):
        super().__init__('lift_controller_adaptive_pid')

        # params
        self.MAX_HEIGHT = DEFAULT_MAX_HEIGHT
        self.MIN_HEIGHT = DEFAULT_MIN_HEIGHT
        self.stopping_delay = DEFAULT_STOPPING_DELAY
        self.safety_extra = SAFETY_EXTRA_MARGIN

        # PID
        self.pid = PID(DEFAULT_PID_P, DEFAULT_PID_I, DEFAULT_PID_D, out_min=-PID_OUTPUT_LIMIT, out_max=PID_OUTPUT_LIMIT)
        self.use_velocity_control = USE_VELOCITY_CONTROL

        # CAN config
        self.CAN_INTERFACE = 'can0'
        self.CAN_BITRATE = 250000
        self.COMMAND_CAN_ID = 0x209

        # state
        self.current_height = 0.0
        self.last_height = None
        self.last_height_time = None
        self.velocity = 0.0  # smoothed velocity (m/s)
        self.target_height = None
        self.is_moving = False
        self.direction = None  # 'UP'/'DOWN'/None

        # connect to CAN
        try:
            self.can_bus = can.interface.Bus(channel=self.CAN_INTERFACE, bustype='socketcan', bitrate=self.CAN_BITRATE)
            self.get_logger().info(f'CAN bus initialized: {self.CAN_INTERFACE}@{self.CAN_BITRATE}')
        except Exception as e:
            self.get_logger().error(f'CAN init failed: {e}')
            rclpy.shutdown()
            return

        # QoS sensor data best-effort
        qos = QoSProfile(depth=10)
        qos.reliability = ReliabilityPolicy.BEST_EFFORT

        # subscriber to encoder height
        self.height_sub = self.create_subscription(Float32, '/fork_height', self.height_cb, qos)

        # service to set height
        self.srv = self.create_service(SetHeight, '/set_lift_height', self.set_height_callback)

        # control timer (not strictly needed if encoder triggers control, but keep for safety)
        self.control_timer = self.create_timer(CHECK_TIMER_PERIOD, self.control_tick)

        # Home: send a single DOWN at startup to ensure limit switch eventually reached
        self.get_logger().info('Startup homing: sending DOWN once.')
        self.send_command('DOWN')

    # ---------- encoder callback ----------
    def height_cb(self, msg: Float32):
        now = time.monotonic()
        h = float(msg.data)
        # update velocity
        if self.last_height is None:
            self.last_height = h
            self.last_height_time = now
            self.velocity = 0.0
        else:
            dt = now - self.last_height_time if self.last_height_time is not None else 1e-6
            if dt <= 0:
                dt = 1e-6
            raw_vel = (h - self.last_height) / dt
            # EWMA smoothing
            self.velocity = (VEL_SMOOTHING_ALPHA * raw_vel) + (1.0 - VEL_SMOOTHING_ALPHA) * self.velocity
            self.last_height = h
            self.last_height_time = now
        self.current_height = h
        # trigger control immediately (fast loop)
        self._evaluate_motion()

    # ---------- service ----------
    def set_height_callback(self, req, resp):
        h = req.height
        if not (self.MIN_HEIGHT <= h <= self.MAX_HEIGHT):
            resp.success = False
            resp.message = f'Invalid target {h:.3f}, allowed [{self.MIN_HEIGHT:.3f}, {self.MAX_HEIGHT:.3f}]'
            return resp

        # Preempt motion safely
        if self.is_moving:
            self.get_logger().info('Preempting existing motion for new request.')
            self.send_command('STOP')
            self.is_moving = False
            time.sleep(0.02)  # short settle

        # If at target already (within small deadband), return success
        if abs(self.current_height - h) <= 0.005:  # 5 mm deadband
            resp.success = True
            resp.message = f'Already at {h:.3f} m'
            return resp

        self.target_height = h
        self.direction = 'UP' if h > self.current_height else 'DOWN'
        self.is_moving = True
        self.pid.reset()
        self.get_logger().info(f'Starting move {self.direction} to {h:.3f} m (current {self.current_height:.3f})')

        # Start motion: for velocity-control mode, we will let control loop set speed.
        # For bang-bang, just send UP/DOWN and let control evaluate when to STOP.
        if self.use_velocity_control:
            # if hardware needs an initial nonzero drive we send full drive then modulate
            self.send_command(self.direction, speed_norm=1.0)
        else:
            self.send_command(self.direction)

        resp.success = True
        resp.message = f'Moving {self.direction.lower()} to {h:.3f} m'
        return resp

    # ---------- main periodic control tick ----------
    def control_tick(self):
        # this function runs at CHECK_TIMER_PERIOD if encoder stops publishing
        # ensures safety checks still happen
        if self.is_moving:
            self._evaluate_motion()

    # ---------- evaluation logic ----------
    def _evaluate_motion(self):
        """Core logic: compute remaining distance, predicted stopping distance, PID output,
           and decide to STOP or modulate speed.
        """
        if not self.is_moving or self.target_height is None:
            return

        h = self.current_height
        v = self.velocity

        # treat very small velocities as zero
        if abs(v) < MIN_VEL_FOR_MARGIN:
            v_for_margin = 0.0
        else:
            v_for_margin = v

        # remaining distance in direction
        if self.direction == 'UP':
            remaining = max(0.0, self.target_height - h)
            moving_speed = max(0.0, v_for_margin)  # only forward speed
        else:
            remaining = max(0.0, h - self.target_height)
            moving_speed = max(0.0, -v_for_margin)  # magnitude for DOWN

        # predicted stopping distance based on measured stopping delay
        predicted_stop_distance = moving_speed * self.stopping_delay

        # Hard safety check: if predicted stopping distance + safety >= remaining => immediate STOP
        if predicted_stop_distance + self.safety_extra >= remaining:
            # immediate stop
            self.get_logger().info(
                f'SAFETY STOP: rem={remaining:.4f} m, vel={moving_speed:.4f} m/s, pred_stop={predicted_stop_distance:.4f} m'
            )
            self.send_command('STOP')
            self._commit_stop()
            return

        # If hardware supports velocity control -> use PID to compute target velocity
        if self.use_velocity_control:
            # desired velocity profile: simple proportional to remaining distance (could be more complex)
            # setpoint = 0 at target, max_speed further away: choose a max_speed estimate
            # For simplicity use normalized setpoint: e.g., target_norm = clamp(remaining / 0.2, 0..1)
            # then compute error between target_norm*max_speed and current speed normalized
            # We'll operate PID on remaining distance to generate speed_norm
            # Error for PID: positive when we need to move faster (remaining large)
            desired_norm = max(0.0, min(1.0, remaining / 0.2))  # 0.2 m ramp distance
            # current_norm approx from moving_speed / estimated max speed. choose est_max_speed
            est_max_speed = 0.20  # m/s (tune for your lift)
            current_norm = moving_speed / est_max_speed if est_max_speed > 0 else 0.0
            err = desired_norm - current_norm
            pid_out = self.pid.step(err)
            # map pid_out (-1..1) to speed_norm (0..1), ensure >= small positive to move
            speed_norm = max(0.0, min(1.0, current_norm + pid_out))
            # if too close to target, ensure we maintain a low speed instead of abrupt full stop
            if remaining < 0.02:  # within 2cm, slow down
                speed_norm = min(speed_norm, 0.2)
            # send speed command
            self.send_command(self.direction, speed_norm=speed_norm)
            return

        # Bang-bang control (no velocity control): we use PID only to predict a soft braking threshold
        # Optionally compute a 'soft_stop_margin' based on velocity and pid-like factor:
        # Use a proportional decel distance = k * moving_speed (k tune)
        soft_k = 0.30  # multiplier (seconds) - tune: larger -> earlier brake
        soft_margin = moving_speed * soft_k
        # If remaining <= soft_margin, send STOP (soft stop)
        if remaining <= soft_margin + self.safety_extra:
            self.get_logger().info(
                f'SOFT STOP (bang-bang): rem={remaining:.4f}, vel={moving_speed:.4f}, soft_margin={soft_margin:.4f}'
            )
            self.send_command('STOP')
            self._commit_stop()
            return

        # otherwise, keep moving (no modulation)
        # ensure motor commanded (re-send periodically if necessary)
        # (Optional) do a heartbeat to maintain command if needed:
        # self.send_command(self.direction)

    def _commit_stop(self):
        # finalize after a STOP: snap height, clear motion state
        self.is_moving = False
        self.direction = None
        # snap to exact target (helps avoid small rounding)
        self.current_height = float(self.target_height)
        self.target_height = None
        self.pid.reset()
        self.get_logger().info(f'Stopped. New height={self.current_height:.3f} m')

    # ---------- CAN command transmitter ----------
    def send_command(self, cmd: str, speed_norm: float = None):
        """
        If use_velocity_control is True and speed_norm provided (0..1),
        encode speed into CAN message (byte layout must be supported by your motor firmware).
        If speed_norm is None or use_velocity_control False, send UP/DOWN/STOP as before.
        WARNING: Ensure your actuator understands the message format below before turning on velocity mode.
        """
        if cmd not in ('UP', 'DOWN', 'STOP'):
            self.get_logger().error(f'Invalid cmd {cmd}')
            return

        # default legacy commands
        if not self.use_velocity_control or speed_norm is None:
            if cmd == 'UP':
                data = [0x01,0x00,0x00,0x00,0x00,0x00,0x00,0x00]
            elif cmd == 'DOWN':
                data = [0x00,0x00,0x00,0x00,0x00,0x00,0x01,0x00]
            else:
                data = [0x00,0x00,0x01,0x00,0x00,0x00,0x00,0x00]
        else:
            # velocity-control encoding (EXAMPLE)
            # We assume byte0 = direction/mode, byte1 = speed (0..255)
            # Your firmware must support this format; change as needed.
            speed_byte = int(max(0.0, min(1.0, speed_norm)) * 255)
            if cmd == 'UP':
                data = [0x11, speed_byte, 0,0,0,0,0,0]
            elif cmd == 'DOWN':
                data = [0x12, speed_byte, 0,0,0,0,0,0]
            else:
                data = [0x10, 0,0,0,0,0,0,0]

        try:
            self.can_bus.send(can.Message(arbitration_id=self.COMMAND_CAN_ID, data=data, is_extended_id=False))
        except Exception as e:
            self.get_logger().error(f'CAN TX error: {e}')

    # ---------- cleanup ----------
    def destroy(self):
        try:
            if hasattr(self, 'can_bus') and self.can_bus is not None:
                self.can_bus.shutdown()
        except Exception:
            pass
        super().destroy_node()


def main(args=None):
    rclpy.init(args=args)
    node = LiftController()
    try:
        rclpy.spin(node)
    finally:
        try:
            node.send_command('STOP')
        except Exception:
            pass
        node.destroy()
        rclpy.shutdown()


if __name__ == '__main__':
    main()

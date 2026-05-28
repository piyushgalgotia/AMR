#!/usr/bin/env python3
import rclpy
from rclpy.node import Node
from example_interfaces.srv import SetHeight
from std_msgs.msg import Float32
import can
import time
# ---------- Subscription for real-time encoder height ----------
from rclpy.qos import QoSProfile, ReliabilityPolicy
# import rclpy.logging
# rclpy.logging.set_logger_level('lift_controller', rclpy.logging.LoggingSeverity.DEBUG)

class LiftController(Node):
    def __init__(self):
        super().__init__('lift_controller')

        # ---------- constants (tune these) ----------
        self.MAX_HEIGHT = 1.60  # meters
        self.MIN_HEIGHT = 0.0
        # target accuracy you requested
        self.TARGET_ACCURACY = 0.001  # 1 mm desired final accuracy

        # zones (meters)
        self.COARSE_ZONE = 0.05   # >5cm: full speed
        self.FINE_ZONE = 0.010    # <=1cm: pulse creep region

        # initial hydraulic delay guess (seconds), will adapt
        self.hydraulic_delay = 0.2
        # EMA alpha for adaptive delay update (0-1). Higher -> faster adapt.
        self.tau_alpha = 0.6

        # CAN config
        self.CAN_INTERFACE = 'can0'
        self.CAN_BITRATE = 250_000
        self.COMMAND_CAN_ID = 0x209

        # ---------- state ----------
        self.current_height = 0.0
        self.target_height = None
        self.direction = None  # 'UP' or 'DOWN'
        self.is_moving = False

        # velocity estimation (event-driven safe)
        self._last_height = None               # last published height (regardless of source)
        self._last_time = None                 # last ROS-clock timestamp for any height msg (seconds)
        self._last_height_update = None        # wall time of last height msg (used to detect staleness)
        self._last_real_update = None          # ROS-clock time of last *real* (value-changing) sample
        self._vel_buffer = []                  # store last N instantaneous velocities (from real samples)
        self.VEL_BUFFER_SIZE = 6               # smoothing window (samples)
        self.velocity = 0.0
        self.velocity_valid = False            # only true when we have recent *real* samples suitable for velocity

        # thresholds for event-driven input
        self.MAX_DT_FOR_VALID_VEL = 0.5   # 50 ms - if dt larger, velocity considered unreliable
        self.MAX_DT_CLAMP = 0.05           # clamp dt when computing v to this max to avoid tiny v
        self.HEIGHT_CHANGE_MIN = 0.0005    # 0.5 mm: min change to consider a sample "real" (distinguish heartbeat)

        # adaptive tau estimation                                                                                                                   
        self._stop_request_time = None
        self._measuring_tau = False
        self._pre_stop_velocity = 0.0

        # tau sanity bounds and pre-stop requirement
        self.TAU_MIN = 0.005    # 5 ms — ignore anything shorter (likely noise)
        self.TAU_MAX = 0.6      # 600 ms — ignore anything longer (stale)
        self.PRESTOP_VEL_MIN = 0.002  # m/s; require some motion before measuring tau

        # pulse creeping state (fine control)
        self._pulse_on = False
        self._pulse_deadline = 0.0
        # minimum pulse window and scaling
        self.PULSE_WINDOW = 0.08   # 80 ms window for duty cycle
        self.PULSE_MIN = 0.02      # min ON 20 ms
        self.PULSE_MAX = 0.150     # max ON 150 ms (conservative)
        self.PULSE_GAP = 0.12      # gap between pulses in seconds (STOP time)
        self._last_command_sent = None
        self._last_cmd_time = 0.0

        # safety
        self.MOVE_TIMEOUT = 20.0  # seconds max for any move
        self._move_start_time = None

        # stall detection parameters (time-based)
        self.STALL_VEL_THRESHOLD = 5e-4  # m/s small velocity threshold
        self.STALL_TIME_LIMIT = 0.6      # seconds of near-zero velocity => stall
        self._stall_since = None

        # stale warning throttle
        self._last_stale_warn = 0.0
        self.STALE_WARN_INTERVAL = 2.0  # seconds between stale warnings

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

        # feedback timer: 50ms supervisor (keeps higher-level checks)
        self.feedback_timer = self.create_timer(0.05, self.feedback_update)

    # --------------------- encoder callback and velocity -----------------------
    def height_callback(self, msg):
        """Update real-time fork height and estimate velocity (robust to event-driven timing).
        Option B: heartbeats (repeated identical heights) are used only to mark freshness and do not
        count as 'real' samples for velocity / tau measurement. Velocity is computed only when
        height changed by at least HEIGHT_CHANGE_MIN."""
        # wall time for staleness detection
        now_wall = time.time()
        # ROS clock for timestamping sensor reading and tau timing
        now = self.get_clock().now().nanoseconds * 1e-9  # seconds
        h = float(msg.data)

        # update wall-time of last received height (any source)
        self._last_height_update = now_wall

        # If first sample ever seen
        if self._last_height is None:
            self._last_height = h
            self._last_time = now
            self.current_height = h
            self.velocity_valid = False
            return

        # Compute dt relative to last ROS-clock timestamp for any sample
        dt = now - self._last_time
        if dt <= 0:
            return

        # Decide whether this sample is a "real" changing sample vs heartbeat (repeat)
        height_delta = h - self._last_height
        is_real_sample = abs(height_delta) >= self.HEIGHT_CHANGE_MIN

        # For safety, clamp dt used to compute instantaneous velocity
        dt_for_calc = min(dt, self.MAX_DT_CLAMP)

        if is_real_sample:
            # instantaneous velocity based on measured delta and clamped dt
            v_inst = (height_delta) / dt_for_calc

            # append to buffer and compute moving average
            self._vel_buffer.append(v_inst)
            if len(self._vel_buffer) > self.VEL_BUFFER_SIZE:
                self._vel_buffer.pop(0)
            self.velocity = sum(self._vel_buffer) / len(self._vel_buffer)

            # update last_real_update time (ROS clock)
            self._last_real_update = now

            # velocity considered valid only if dt is not too large (frequent enough samples)
            self.velocity_valid = dt <= self.MAX_DT_FOR_VALID_VEL

        else:
            # heartbeat or very tiny change: do NOT update velocity buffer
            # but keep current velocity and mark velocity_valid=False (we will not use it)
            self.velocity_valid = False

        # update lasts (always update last_height/time to keep freshness)
        self._last_height = h
        self._last_time = now
        self.current_height = h

        # If we are currently measuring tau, only finalize measurement if velocity_valid and near zero
        if self._measuring_tau and self.velocity_valid:
            # Only consider tau measurement if the measured velocity has dropped below threshold
            if abs(self.velocity) >= self.STALL_VEL_THRESHOLD:
                t_zero = now
                tau_measured = t_zero - self._stop_request_time
                # Sanity: require tau measured within bounds and that we had meaningful pre-stop velocity
                if tau_measured > 0 and (self.TAU_MIN <= tau_measured <= self.TAU_MAX):
                    # update EMA
                    old = self.hydraulic_delay
                    self.hydraulic_delay = (self.tau_alpha * tau_measured +
                                            (1 - self.tau_alpha) * self.hydraulic_delay)
                    self.get_logger().info(
                        f"Measured tau {tau_measured:.3f}s -> updated hydraulic_delay {self.hydraulic_delay:.3f}s (was {old:.3f}s)"
                    )
                else:
                    self.get_logger().warning(
                        f"Ignored tau measurement {tau_measured:.3f}s (out-of-range or invalid)."
                    )
                self._measuring_tau = False
            else:
                self.get_logger().warning("No tau required")

    # --------------------- service handler -----------------------
    def set_height_callback(self, request, response):
        h = request.height

        if not (self.MIN_HEIGHT <= h <= self.MAX_HEIGHT):
            response.success = False
            response.message = f"Invalid height {h:.3f}, allowed range {self.MIN_HEIGHT}-{self.MAX_HEIGHT}"
            return response

        # Preempt existing motion safely
        if self.is_moving:
            self._issue_stop_and_record_tau()
            self.is_moving = False

        # Already at target?
        if abs(h - self.current_height) <= self.TARGET_ACCURACY:
            response.success = True
            response.message = f"Already at {h:.3f} m (within {self.TARGET_ACCURACY} m)"
            return response

        # Decide direction
        self.direction = "UP" if h > self.current_height else "DOWN"
        self.target_height = h
        self.is_moving = True
        self._move_start_time = time.time()
        self._stall_since = None

        self.get_logger().info(f"Requested move {self.direction} from {self.current_height:.3f} to {h:.3f}")
        # start moving
        self._send_if_changed(self.direction)
        response.success = True
        response.message = f"Started moving {self.direction.lower()} to {h:.3f} m"
        return response

    # --------------------- feedback loop -----------------------
    def feedback_update(self):
        """50ms supervisor: predictive stop, pulse creep, safety checks.
        Option B: heartbeat-only updates do NOT affect velocity/τ — velocity must come from real changing samples."""
        if not self.is_moving or self.target_height is None:
            return

        now_time = time.time()

        # Safety: move timeout
        if (self._move_start_time is not None) and (now_time - self._move_start_time > self.MOVE_TIMEOUT):
            self.get_logger().error("Movement timeout - stopping for safety")
            self._issue_stop_and_record_tau()
            self.is_moving = False
            return

        # If we haven't received any height update for a while, freeze actions (safety)
        if (self._last_height_update is None) or ((now_time - self._last_height_update) > 0.2):
            # too long without encoder updates; stop commanding further pulses
            # Throttle warnings to avoid log spam
            if (now_time - self._last_stale_warn) >= self.STALE_WARN_INTERVAL:
                # self.get_logger().debug("Height updates stale — issuing STOP and pausing motion until updates resume")
                self._last_stale_warn = now_time
            self._send_if_changed("STOP")
            # don't clear is_moving so this can be resumed when updates come back
            return

        h = self.current_height
        t = self.target_height
        v = self.velocity
        vel_ok = self.velocity_valid

        # Stall detection (time-based) - only meaningful when velocity_valid
        if vel_ok:
            # print(f"h: {h}, t : {t}, v : {v}, vel_ok: {vel_ok} ")
            if abs(v) <= self.STALL_VEL_THRESHOLD:
                if self._stall_since is None:
                    self._stall_since = now_time
                elif (now_time - self._stall_since) > self.STALL_TIME_LIMIT:
                    self.get_logger().error("Stall detected (time-based) - stopping")
                    self._issue_stop_and_record_tau()
                    self.is_moving = False
                    return
            else:
                self._stall_since = None
        else:
            # cannot reliably detect stall without velocity; skip stall logic
            self._stall_since = None

        # Predictive stopping calculation
        if vel_ok:
            # Use measured velocity for overshoot prediction
            if self.direction == "UP":
                v_pos = max(0.0, v)
                overshoot = v_pos * self.hydraulic_delay
                stop_threshold = t - overshoot
                # safety: do not overshoot threshold below target accuracy
                stop_threshold = min(stop_threshold, t - self.TARGET_ACCURACY)
                if h >= stop_threshold:
                    self.get_logger().debug(f"Predictive STOP (vel valid): h={h:.4f} t={t:.4f} v={v_pos:.4f} tau={self.hydraulic_delay:.3f}")
                    self._issue_stop_and_record_tau()
                    # remain in moving state until fine creep finishes
                    return

            elif self.direction == "DOWN":
                v_neg = min(0.0, v)
                overshoot = abs(v_neg) * self.hydraulic_delay
                stop_threshold = t + overshoot
                stop_threshold = max(stop_threshold, t + self.TARGET_ACCURACY)
                if h <= stop_threshold:
                    self.get_logger().debug(f"Predictive STOP (vel valid): h={h:.4f} t={t:.4f} v={v_neg:.4f} tau={self.hydraulic_delay:.3f}")
                    self._issue_stop_and_record_tau()
                    return
        else:
            # velocity invalid (updates sparse or only heartbeats) -> use conservative fixed early stop
            FALLBACK_OVERSHOOT = 0.020  # 20 mm conservative fallback
            if self.direction == "UP":
                stop_threshold = t - FALLBACK_OVERSHOOT
                stop_threshold = min(stop_threshold, t - self.TARGET_ACCURACY)
                if h >= stop_threshold:
                    self.get_logger().debug("Predictive STOP (vel invalid): using fallback overshoot")
                    self._issue_stop_and_record_tau()
                    return
            else:  # DOWN
                stop_threshold = t + FALLBACK_OVERSHOOT
                stop_threshold = max(stop_threshold, t + self.TARGET_ACCURACY)
                if h <= stop_threshold:
                    self.get_logger().debug("Predictive STOP (vel invalid): using fallback overshoot")
                    self._issue_stop_and_record_tau()
                    return

        # Fine approach / pulse creeping
        err = t - h
        abs_err = abs(err)

        # If already within accuracy -> final STOP and finish
        if abs_err <= self.TARGET_ACCURACY:
            self.get_logger().info(f"Reached target within accuracy: {h:.4f} m (err {err:.4f} m)")
            self._send_if_changed("STOP")
            self.is_moving = False
            self.target_height = None
            return

        # If within FINE_ZONE -> pulse creeping. But if updates are sparse, be conservative.
        if abs_err <= self.FINE_ZONE:
            # If we don't have velocity from real samples, avoid pulsing aggressively
            if not vel_ok:
                # minimal safe pulses or skip until velocity becomes valid
                self._send_if_changed("STOP")
                return

            # Decide pulse direction
            pulse_direction = "UP" if err > 0 else "DOWN"

            # Pulse scheduling: compute duty based on error magnitude (bigger err -> longer pulses)
            norm = min(1.0, max(0.0, (abs_err - self.TARGET_ACCURACY) / (self.FINE_ZONE - self.TARGET_ACCURACY)))
            on_time = self.PULSE_MIN + norm * (self.PULSE_MAX - self.PULSE_MIN)
            on_time = min(on_time, self.PULSE_WINDOW)

            # Pulse state machine using time.time()
            now = time.time()
            if not self._pulse_on:
                # ready to start a new pulse only if we have recent real encoder updates
                if now >= self._pulse_deadline and self._last_real_update is not None and (now - self._last_height_update) <= 0.1:
                    self._pulse_on = True
                    self._pulse_deadline = now + on_time
                    self._send_if_changed(pulse_direction)
                else:
                    self._send_if_changed("STOP")
            else:
                # currently in ON pulse
                if now >= self._pulse_deadline:
                    # finish pulse -> set next gap
                    self._pulse_on = False
                    self._pulse_deadline = now + self.PULSE_GAP
                    self._send_if_changed("STOP")
                else:
                    # keep pulse on
                    self._send_if_changed(pulse_direction)

            return

        # If not in fine zone, ensure we are still commanding movement full speed
        if abs_err > self.COARSE_ZONE:
            cmd = "UP" if err > 0 else "DOWN"
            self._send_if_changed(cmd)
            return

        # within COARSE_ZONE but outside FINE_ZONE -> slow approach by predictive stop only
        cmd = "UP" if err > 0 else "DOWN"
        self._send_if_changed(cmd)

    # --------------------- utilities -----------------------
    def _issue_stop_and_record_tau(self):
        """Send STOP and (conditionally) start measuring hydraulic delay until velocity ~ 0.
        Under Option B: only measure tau when pre-stop velocity was from real samples and above threshold."""
        # send STOP
        self._send_if_changed("STOP")

        # record stop request time in same timebase as used in height_callback (ROS clock seconds)
        self._stop_request_time = self.get_clock().now().nanoseconds * 1e-9

        # snapshot pre-stop velocity only if it was valid (i.e., came from real samples)
        self._pre_stop_velocity = self.velocity if self.velocity_valid else 0.0

        # Only attempt to measure tau if:
        # - pre-stop velocity was reasonably large
        # - we have recent real samples (last_real_update not None and recent)
        now_ros = self.get_clock().now().nanoseconds * 1e-9
        have_recent_real = (self._last_real_update is not None) and ((now_ros - self._last_real_update) <= self.MAX_DT_FOR_VALID_VEL)

        if abs(self._pre_stop_velocity) >= self.PRESTOP_VEL_MIN and have_recent_real:
            self._measuring_tau = True
            self.get_logger().debug(f"STOP issued; will measure tau (pre-stop v={self._pre_stop_velocity:.4f} m/s).")
        else:
            self._measuring_tau = False
            self.get_logger().debug("STOP issued; skipping tau measurement (pre-stop vel too small or no recent real sample).")

    def _send_if_changed(self, cmd: str):
        """Send CAN command only if changed (reduces CAN traffic)."""
        now = time.time()
        # Debounce: do not spam same command faster than 10ms
        if self._last_command_sent == cmd and (now - self._last_cmd_time) < 0.01:
            return
        self._last_command_sent = cmd
        self._last_cmd_time = now
        self.send_command(cmd)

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
        try:
            node.send_command("STOP")
        except Exception:
            pass
        if hasattr(node, 'can_bus'):
            try:
                node.can_bus.shutdown()
            except Exception:
                pass
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()

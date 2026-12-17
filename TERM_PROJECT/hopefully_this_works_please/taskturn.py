"""Closed-loop relative-angle turn task using BNO055 heading feedback.

Motor velocity setpoints are wheel rad/s.  On this Romi, negative setpoints
move each wheel forward; a positive CCW turn therefore requests positive left
wheel speed and negative right wheel speed.
"""

import math
from time import ticks_ms, ticks_diff, ticks_add


class TaskTurn:
    S_WAIT = 0
    S_TURN = 1
    S_COMPLETE = 2
    S_STOP = 3
    S_ERROR = 4

    # Reserve margin for residual motion after the brake is released.
    ANGLE_TOLERANCE_RAD = math.radians(0.65)
    SETTLE_YAW_RATE_RAD_S = math.radians(2.0)
    SETTLE_WHEEL_SPEED_RAD_S = 0.45
    SETTLE_TIME_MS = 180
    BRAKE_LOOKAHEAD_S = 0.10
    TRIM_ZONE_RAD = math.radians(6.0)
    TRIM_SPEED_RAD_S = 0.85
    TRIM_PULSE_MS = 100
    TRIM_BRAKE_MS = 180
    KP_TURN = 6.0
    KD_TURN = 0.50
    MIN_TURN_COMMAND_RAD_S = 0.45
    DEFAULT_MAX_WHEEL_SPEED_RAD_S = 1.5
    DEFAULT_TIMEOUT_MS_PER_DEG = 45
    MIN_TIMEOUT_MS = 5000
    MAX_ABS_TURN_DEG = 720.0
    MAX_OVERSHOOT_RAD = math.radians(90.0)
    WRONG_DIRECTION_RAD = math.radians(5.0)

    def __init__(self, imu, left_data, right_data, shared=None):
        self.imu = imu
        self.left_data = left_data
        self.right_data = right_data
        self.shared = shared
        self.running = False
        self.state = self.S_WAIT
        self.error = None
        self.stop_reason = None
        self.completed = False
        self.desired_angle_deg = 0.0
        self.desired_angle_rad = 0.0
        self.turn_progress_rad = 0.0
        self.heading_previous_rad = 0.0
        self.max_wheel_speed_rad_s = self.DEFAULT_MAX_WHEEL_SPEED_RAD_S
        self.start_ms = 0
        self.timeout_ms = self.MIN_TIMEOUT_MS
        self.settle_started_ms = None

    @staticmethod
    def _wrap_pi(angle):
        return (angle + math.pi) % (2.0 * math.pi) - math.pi

    @staticmethod
    def _finite(value):
        return not (math.isnan(value) or math.isinf(value))

    def start(self, desired_angle_deg,
              max_wheel_speed_rad_s=DEFAULT_MAX_WHEEL_SPEED_RAD_S,
              timeout_ms=None, angle_tolerance_deg=None,
              trim_pulse_ms=TRIM_PULSE_MS, trim_brake_ms=TRIM_BRAKE_MS):
        """Begin a relative turn; positive degrees rotate CCW/left."""
        desired_angle_deg = float(desired_angle_deg)
        max_wheel_speed_rad_s = abs(float(max_wheel_speed_rad_s))
        if not self._finite(desired_angle_deg):
            raise ValueError("Turn angle must be finite")
        if abs(desired_angle_deg) > self.MAX_ABS_TURN_DEG:
            raise ValueError("Turn angle exceeds the 720 degree safety limit")
        if not self._finite(max_wheel_speed_rad_s) or max_wheel_speed_rad_s <= 0:
            raise ValueError("Maximum turn wheel speed must be finite and positive")
        if self.running:
            raise RuntimeError("Turn task is already running")
        if timeout_ms is not None and int(timeout_ms) <= 0:
            raise ValueError("Turn timeout must be positive")
        trim_pulse_ms, trim_brake_ms = int(trim_pulse_ms), int(trim_brake_ms)
        if trim_pulse_ms <= 0 or trim_brake_ms <= 0:
            raise ValueError("Turn trim timings must be positive")
        angle_tolerance_rad = self.ANGLE_TOLERANCE_RAD
        if angle_tolerance_deg is not None:
            angle_tolerance_rad = math.radians(float(angle_tolerance_deg))
            if not self._finite(angle_tolerance_rad) or angle_tolerance_rad <= 0:
                raise ValueError("Turn angle tolerance must be finite and positive")

        heading = float(self.imu.heading_rad())
        if not self._finite(heading):
            raise ValueError("Invalid IMU heading at turn start")
        if self.shared is not None and not self.shared.begin_task("turn"):
            raise RuntimeError("Another behavior owns the wheel requests")

        self.desired_angle_deg = desired_angle_deg
        self.desired_angle_rad = math.radians(desired_angle_deg)
        self.turn_progress_rad = 0.0
        self.heading_previous_rad = heading
        self.max_wheel_speed_rad_s = max_wheel_speed_rad_s
        self.angle_tolerance_rad = angle_tolerance_rad
        self.trim_pulse_ms = trim_pulse_ms
        self.trim_brake_ms = trim_brake_ms
        self.start_ms = ticks_ms()
        if timeout_ms is None:
            timeout_ms = max(
                self.MIN_TIMEOUT_MS,
                int(abs(desired_angle_deg) * self.DEFAULT_TIMEOUT_MS_PER_DEG)
            )
        self.timeout_ms = int(timeout_ms)
        if self.timeout_ms <= 0:
            raise ValueError("Turn timeout must be positive")
        self.settle_started_ms = None
        self.trim_started_ms = None
        self.trim_brake_until_ms = None
        self.error = None
        self.stop_reason = None
        self.completed = False
        for wheel in (self.left_data, self.right_data):
            wheel.velocity_setpoint = 0.0
            wheel.brake_at_zero = True
            wheel.drive_in_request_direction = True
        self.running = True
        self.state = self.S_TURN

    def _write_turn_command(self, heading_error, yaw_rate):
        # PD control on heading error and measured yaw rate.
        command = self.KP_TURN * heading_error - self.KD_TURN * yaw_rate
        command = max(-self.max_wheel_speed_rad_s,
                      min(self.max_wheel_speed_rad_s, command))
        if command * heading_error <= 0:
            command = 0.0
        else:
            minimum = min(self.MIN_TURN_COMMAND_RAD_S, self.max_wheel_speed_rad_s)
            magnitude = max(abs(command), minimum)
            command = -magnitude if command < 0 else magnitude

        self.left_data.velocity_setpoint = command
        self.right_data.velocity_setpoint = -command

    def _trim_command(self, now, heading_error, wheel_speed, yaw_rate, brake):
        """Give stiction one bounded pulse, then let the chassis stop."""
        if self.trim_started_ms is not None:
            if brake or ticks_diff(now, self.trim_started_ms) >= self.trim_pulse_ms:
                self.trim_started_ms = None
                self.trim_brake_until_ms = ticks_add(now, self.trim_brake_ms)
        elif not brake and self.trim_brake_until_ms is None:
            if (wheel_speed <= self.SETTLE_WHEEL_SPEED_RAD_S and
                    abs(yaw_rate) <= self.SETTLE_YAW_RATE_RAD_S):
                self.trim_started_ms = now
        if self.trim_brake_until_ms is not None:
            if ticks_diff(now, self.trim_brake_until_ms) >= 0:
                self.trim_brake_until_ms = None
            return 0.0
        if self.trim_started_ms is None:
            return 0.0
        speed = min(self.TRIM_SPEED_RAD_S, self.max_wheel_speed_rad_s)
        return speed if heading_error > 0 else -speed

    def _release(self):
        for wheel in (self.left_data, self.right_data):
            wheel.velocity_setpoint = 0.0
            wheel.brake_at_zero = False
            wheel.drive_in_request_direction = False
        self.running = False
        if self.shared is not None:
            self.shared.complete_task("turn")

    def _fail(self, reason):
        self.error = str(reason)
        self.stop_reason = "error"
        self._release()
        self.state = self.S_ERROR

    def _complete(self):
        self.completed = True
        self.stop_reason = "complete"
        self._release()
        self.state = self.S_COMPLETE

    def stop(self, reason="operator"):
        self.stop_reason = reason
        self._release()
        self.state = self.S_STOP

    def update(self):
        """Perform one nonblocking closed-loop control/settle iteration."""
        if not self.running:
            return self.state
        try:
            now = ticks_ms()
            heading = float(self.imu.heading_rad())
            yaw_rate = float(self.imu.yaw_rate_rad_s())
            if not self._finite(heading) or not self._finite(yaw_rate):
                raise ValueError("Invalid IMU heading or yaw-rate measurement")
            if ticks_diff(now, self.start_ms) > self.timeout_ms:
                raise RuntimeError("Turn maneuver timed out")

            # Sum wrapped increments so commanded turns larger than 180 deg
            # are also represented correctly as a continuous relative angle.
            self.turn_progress_rad += self._wrap_pi(
                heading - self.heading_previous_rad
            )
            self.heading_previous_rad = heading
            heading_error = self.desired_angle_rad - self.turn_progress_rad
            if ((self.desired_angle_rad > 0 and self.turn_progress_rad < -self.WRONG_DIRECTION_RAD)
                    or (self.desired_angle_rad < 0 and self.turn_progress_rad > self.WRONG_DIRECTION_RAD)):
                raise RuntimeError(
                    "Turn moved opposite to its target. Wheel request L/R %.2f / %.2f, "
                    "encoder L/R %.2f / %.2f rad/s, IMU yaw %+.1f deg/s (CCW positive)"
                    % (self.left_data.velocity_setpoint, self.right_data.velocity_setpoint,
                       self.left_data.measured_speed_rad_s, self.right_data.measured_speed_rad_s,
                       math.degrees(yaw_rate)))
            if abs(self.turn_progress_rad) > (
                    abs(self.desired_angle_rad) + self.MAX_OVERSHOOT_RAD):
                raise RuntimeError("Turn exceeded the allowed rotation envelope")

            in_tolerance = abs(heading_error) <= self.angle_tolerance_rad
            approaching = heading_error * yaw_rate > 0
            brake_early = approaching and abs(heading_error) <= abs(yaw_rate) * self.BRAKE_LOOKAHEAD_S
            wheel_speed = max(abs(self.left_data.measured_speed_rad_s),
                              abs(self.right_data.measured_speed_rad_s))
            reversing = heading_error * yaw_rate < 0 and abs(yaw_rate) > self.SETTLE_YAW_RATE_RAD_S
            brake = in_tolerance or brake_early or reversing
            trim = (abs(heading_error) <= self.TRIM_ZONE_RAD or
                    self.trim_started_ms is not None or self.trim_brake_until_ms is not None)
            if trim:
                command = self._trim_command(now, heading_error, wheel_speed, yaw_rate, brake)
                self.left_data.velocity_setpoint = command
                self.right_data.velocity_setpoint = -command
            elif brake:
                self.left_data.velocity_setpoint = 0.0
                self.right_data.velocity_setpoint = 0.0
            else:
                self._write_turn_command(heading_error, yaw_rate)

            if (in_tolerance and abs(yaw_rate) <= self.SETTLE_YAW_RATE_RAD_S
                    and wheel_speed <= self.SETTLE_WHEEL_SPEED_RAD_S):
                if self.settle_started_ms is None:
                    self.settle_started_ms = now
                elif ticks_diff(now, self.settle_started_ms) >= self.SETTLE_TIME_MS:
                    self._complete()
            else:
                self.settle_started_ms = None
        except Exception as exc:
            self._fail(exc)
        return self.state

    def taskturn_gen_fcn(self):
        while True:
            if (not self.running and self.shared is not None and
                    self.shared.is_task_requested("turn")):
                try:
                    args = self.shared.get_requested_args("turn") or {}
                    self.start(**args)
                except Exception as exc:
                    self._fail("Invalid turn request: " + str(exc))
            if self.running:
                self.update()
            yield self.state

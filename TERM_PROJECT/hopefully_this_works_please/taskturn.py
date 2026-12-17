"""Closed-loop relative-angle turn task using BNO055 heading feedback.

Motor velocity setpoints are wheel rad/s.  On this Romi, negative setpoints
move each wheel forward; a positive CCW turn therefore requests positive left
wheel speed and negative right wheel speed.
"""

import math
from time import ticks_ms, ticks_diff


class TaskTurn:
    S_WAIT = 0
    S_TURN = 1
    S_COMPLETE = 2
    S_STOP = 3
    S_ERROR = 4

    ANGLE_TOLERANCE_RAD = math.radians(1.5)
    SETTLE_YAW_RATE_RAD_S = 0.12
    SETTLE_SAMPLES = 5
    KP_TURN = 6.0
    KD_TURN = 0.50
    MIN_TURN_COMMAND_RAD_S = 0.45
    DEFAULT_MAX_WHEEL_SPEED_RAD_S = 3.0
    DEFAULT_TIMEOUT_MS_PER_DEG = 45
    MIN_TIMEOUT_MS = 5000
    MAX_ABS_TURN_DEG = 720.0
    MAX_OVERSHOOT_RAD = math.radians(90.0)

    def __init__(self, imu, left_data, right_data, shared=None):
        self.imu = imu
        self.left_data = left_data
        self.right_data = right_data
        self.shared = shared
        self.go = False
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
        self.settle_count = 0

    @staticmethod
    def _wrap_pi(angle):
        return (angle + math.pi) % (2.0 * math.pi) - math.pi

    @staticmethod
    def _finite(value):
        return not (math.isnan(value) or math.isinf(value))

    def start(self, desired_angle_deg,
              max_wheel_speed_rad_s=DEFAULT_MAX_WHEEL_SPEED_RAD_S,
              timeout_ms=None):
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

        heading = float(self.imu.heading_rad())
        if not self._finite(heading):
            raise ValueError("Invalid IMU heading at turn start")
        if self.shared is not None and not self.shared.begin_task("turn"):
            raise RuntimeError("Another behavior owns the wheel requests")

        self.go = False
        self.desired_angle_deg = desired_angle_deg
        self.desired_angle_rad = math.radians(desired_angle_deg)
        self.turn_progress_rad = 0.0
        self.heading_previous_rad = heading
        self.max_wheel_speed_rad_s = max_wheel_speed_rad_s
        self.start_ms = ticks_ms()
        if timeout_ms is None:
            timeout_ms = max(
                self.MIN_TIMEOUT_MS,
                int(abs(desired_angle_deg) * self.DEFAULT_TIMEOUT_MS_PER_DEG)
            )
        self.timeout_ms = int(timeout_ms)
        if self.timeout_ms <= 0:
            raise ValueError("Turn timeout must be positive")
        self.settle_count = 0
        self.error = None
        self.stop_reason = None
        self.completed = False
        self.left_data.velocity_setpoint = 0.0
        self.right_data.velocity_setpoint = 0.0
        self.running = True
        self.state = self.S_TURN

    def _write_turn_command(self, heading_error, yaw_rate):
        # PD control on heading error and measured yaw rate.
        command = self.KP_TURN * heading_error - self.KD_TURN * yaw_rate
        command = max(-self.max_wheel_speed_rad_s,
                      min(self.max_wheel_speed_rad_s, command))
        if (abs(heading_error) > math.radians(10.0) and
                command * heading_error > 0 and
                abs(command) < self.MIN_TURN_COMMAND_RAD_S):
            command = (self.MIN_TURN_COMMAND_RAD_S
                       if heading_error > 0 else
                       -self.MIN_TURN_COMMAND_RAD_S)

        self.left_data.velocity_setpoint = command
        self.right_data.velocity_setpoint = -command

    def _release(self):
        self.go = False
        self.left_data.velocity_setpoint = 0.0
        self.right_data.velocity_setpoint = 0.0
        self.running = False
        if self.shared is not None:
            self.shared.complete_task("turn")

    def _fail(self, reason):
        self.error = str(reason)
        self.stop_reason = "error"
        if self.shared is not None:
            self.shared.last_task_error = ("turn", self.error)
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
            if abs(self.turn_progress_rad) > (
                    abs(self.desired_angle_rad) + self.MAX_OVERSHOOT_RAD):
                raise RuntimeError("Turn exceeded the allowed rotation envelope")

            if (abs(heading_error) <= self.ANGLE_TOLERANCE_RAD and
                    abs(yaw_rate) <= self.SETTLE_YAW_RATE_RAD_S):
                self.left_data.velocity_setpoint = 0.0
                self.right_data.velocity_setpoint = 0.0
                self.settle_count += 1
                if self.settle_count >= self.SETTLE_SAMPLES:
                    self._complete()
            else:
                self.settle_count = 0
                self._write_turn_command(heading_error, yaw_rate)
                self.state = self.S_TURN
        except Exception as exc:
            self._fail(exc)
        return self.state

    def taskturn_gen_fcn(self):
        while True:
            if (not self.running and self.shared is not None and
                    self.shared.is_task_requested("turn")):
                self.go = True
                try:
                    args = self.shared.get_requested_args("turn") or {}
                    self.start(**args)
                except Exception as exc:
                    self._fail("Invalid turn request: " + str(exc))
            if self.running:
                self.update()
            yield self.state

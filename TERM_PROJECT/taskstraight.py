"""The task performs local dead reckoning with the same wheel scale and heading
integration as GPS.py.  ``backwards=True`` drives backwards.
"""

import math
from time import ticks_ms, ticks_diff


class TaskStraight:
    S_WAIT = 0
    S_DRIVE = 1
    S_SETTLE = 2
    S_COMPLETE = 3
    S_STOP = 4
    S_ERROR = 5

    # Tuning defaults; wheel setpoints are rad/s and forward is negative.
    DEFAULT_MAX_FORWARD_SPEED_RAD_S = 4.0
    MIN_FORWARD_SPEED_RAD_S = 0.65
    DISTANCE_KP = 12.0
    HEADING_KP = 3.0
    YAW_DAMPING = 0.45
    CROSS_TRACK_KP = 1.5
    MAX_STEER_RAD_S = 2.0
    MAX_HEADING_ERROR_RAD = math.radians(45.0)

    # The GPS estimate must lie inside this fixed radius
    GPS_VERIFY_RADIUS_MM = 100.0
    GPS_SETTLE_TIMEOUT_MS = 700
    GPS_SETTLE_SPEED_RAD_S = 0.35
    GPS_SETTLE_SAMPLES = 4
    MIN_TIMEOUT_MS = 8000
    TIMEOUT_MS_PER_MM = 25

    def __init__(self, imu, left_encoder, right_encoder, left_data,
                 right_data, gps, shared=None):
        self.imu = imu
        self.left_encoder = left_encoder
        self.right_encoder = right_encoder
        self.left_data = left_data
        self.right_data = right_data
        self.gps = gps
        self.shared = shared
        self.go = False
        self.running = False
        self.state = self.S_WAIT
        self.error = None
        self.stop_reason = None
        self.completed = False

        # Match the exact odometry scale/sign used by the GPS instance.
        self.wheel_radius_m = gps.wheel_radius_m
        self.ticks_per_wheel_revolution = gps.ticks_per_wheel_revolution
        self.forward_sign = gps.forward_sign
        self.metres_per_tick = gps.metres_per_tick

        self.desired_distance_mm = 0.0
        self.allowable_error_mm = 0.0
        self.max_forward_speed_rad_s = self.DEFAULT_MAX_FORWARD_SPEED_RAD_S
        self.backwards = False
        # +1 means travel along the robot's starting heading; -1 means reverse.
        self.travel_sign = 1
        self.timeout_ms = self.MIN_TIMEOUT_MS
        self.start_ms = 0
        self.start_left_ticks = 0
        self.start_right_ticks = 0
        self.previous_left_ticks = 0
        self.previous_right_ticks = 0
        self.start_imu_heading_rad = 0.0
        self.previous_relative_heading_rad = 0.0
        self.start_gps_x_m = 0.0
        self.start_gps_y_m = 0.0
        self.start_gps_heading_rad = 0.0
        self.target_gps_x_m = 0.0
        self.target_gps_y_m = 0.0
        self.local_x_m = 0.0
        self.local_y_m = 0.0
        self.progress_m = 0.0
        self.gps_endpoint_error_mm = None
        self.settle_start_ms = 0
        self.settle_count = 0

    @staticmethod
    def _wrap_pi(angle):
        return (angle + math.pi) % (2.0 * math.pi) - math.pi

    @staticmethod
    def _finite(value):
        return not (math.isnan(value) or math.isinf(value))

    @staticmethod
    def _encoder_position(encoder):
        getter = getattr(encoder, "get_total_position", None)
        if getter is not None:
            return getter()
        return encoder.get_position()

    def start(self, distance_mm, allowable_error_mm,
              max_forward_speed_rad_s=DEFAULT_MAX_FORWARD_SPEED_RAD_S,
              timeout_ms=None, backwards=False):
        """Start a straight move; distance/tolerance are mm and distance is positive.

        ``backwards=True`` reverses the wheel setpoints while preserving the
        robot's initial body heading.  Progress remains positive in either
        direction, so the same distance and allowable-error inputs apply.
        """
        distance_mm = float(distance_mm)
        allowable_error_mm = float(allowable_error_mm)
        max_forward_speed_rad_s = abs(float(max_forward_speed_rad_s))
        if not self._finite(distance_mm) or distance_mm <= 0:
            raise ValueError("Straight distance must be finite and positive")
        if (not self._finite(allowable_error_mm) or
                allowable_error_mm < 0 or allowable_error_mm >= distance_mm):
            raise ValueError("Allowable error must be >= 0 and less than distance")
        if (not self._finite(max_forward_speed_rad_s) or
                max_forward_speed_rad_s <= 0):
            raise ValueError("Maximum forward speed must be positive")
        if self.running:
            raise RuntimeError("Straight task is already running")
        if timeout_ms is not None and int(timeout_ms) <= 0:
            raise ValueError("Straight-task timeout must be positive")
        if not self.gps.shared.gps_valid:
            raise RuntimeError("GPS position is not valid at straight-task start")

        heading = float(self.imu.heading_rad())
        if not self._finite(heading):
            raise ValueError("Invalid IMU heading at straight-task start")
        if self.shared is not None and not self.shared.begin_task("straight"):
            raise RuntimeError("Another behavior owns the wheel requests")

        self.go = False
        self.desired_distance_mm = distance_mm
        self.allowable_error_mm = allowable_error_mm
        self.max_forward_speed_rad_s = max_forward_speed_rad_s
        self.backwards = bool(backwards)
        self.travel_sign = -1 if self.backwards else 1
        if timeout_ms is None:
            timeout_ms = max(
                self.MIN_TIMEOUT_MS,
                int(distance_mm * self.TIMEOUT_MS_PER_MM)
            )
        self.timeout_ms = int(timeout_ms)
        if self.timeout_ms <= 0:
            raise ValueError("Straight-task timeout must be positive")

        self.start_ms = ticks_ms()
        self.start_left_ticks = self._encoder_position(self.left_encoder)
        self.start_right_ticks = self._encoder_position(self.right_encoder)
        self.previous_left_ticks = self.start_left_ticks
        self.previous_right_ticks = self.start_right_ticks
        self.start_imu_heading_rad = heading
        self.previous_relative_heading_rad = 0.0

        self.start_gps_x_m = float(self.gps.x_m)
        self.start_gps_y_m = float(self.gps.y_m)
        # GPS's heading is already relative to its launch axis, so this angle
        # places the requested endpoint in the same global x/y frame.
        self.start_gps_heading_rad = float(self.gps.shared.heading_rad)
        target_m = distance_mm / 1000.0
        # Reverse travel has the same body heading but an endpoint behind the
        # robot.  GPS uses signed wheel displacement, so project by travel_sign.
        self.target_gps_x_m = (
            self.start_gps_x_m + self.travel_sign * target_m *
            math.cos(self.start_gps_heading_rad)
        )
        self.target_gps_y_m = (
            self.start_gps_y_m + self.travel_sign * target_m *
            math.sin(self.start_gps_heading_rad)
        )

        self.local_x_m = 0.0
        self.local_y_m = 0.0
        self.progress_m = 0.0
        self.gps_endpoint_error_mm = None
        self.settle_start_ms = 0
        self.settle_count = 0
        self.error = None
        self.stop_reason = None
        self.completed = False
        self.left_data.velocity_setpoint = 0.0
        self.right_data.velocity_setpoint = 0.0
        self.running = True
        self.state = self.S_DRIVE

    def _update_local_odometry(self):
        """Integrate incremental wheel travel exactly as the GPS estimator does."""
        heading = float(self.imu.heading_rad())
        if not self._finite(heading):
            raise ValueError("Invalid IMU heading during straight travel")

        left_ticks = self._encoder_position(self.left_encoder)
        right_ticks = self._encoder_position(self.right_encoder)
        delta_left = left_ticks - self.previous_left_ticks
        delta_right = right_ticks - self.previous_right_ticks
        self.previous_left_ticks = left_ticks
        self.previous_right_ticks = right_ticks

        centre_ticks = 0.5 * (delta_left + delta_right)
        distance_m = self.forward_sign * centre_ticks * self.metres_per_tick
        relative_heading = self._wrap_pi(
            heading - self.start_imu_heading_rad
        )
        heading_change = self._wrap_pi(
            relative_heading - self.previous_relative_heading_rad
        )
        midpoint_heading = self._wrap_pi(
            self.previous_relative_heading_rad + 0.5 * heading_change
        )
        self.local_x_m += distance_m * math.cos(midpoint_heading)
        self.local_y_m += distance_m * math.sin(midpoint_heading)
        self.previous_relative_heading_rad = relative_heading
        # Convert signed body-axis displacement into positive progress toward
        # the requested endpoint for both forward and reverse travel.
        self.progress_m = self.travel_sign * self.local_x_m
        return heading, relative_heading

    def _drive_control(self, relative_heading):
        desired_m = self.desired_distance_mm / 1000.0
        remaining_m = max(0.0, desired_m - self.progress_m)
        speed = min(self.max_forward_speed_rad_s,
                    max(self.MIN_FORWARD_SPEED_RAD_S,
                        self.DISTANCE_KP * remaining_m))

        # Hold the starting heading and correct accumulated cross-track drift.
        heading_error = self._wrap_pi(-relative_heading)
        yaw_rate = float(self.imu.yaw_rate_rad_s())
        if not self._finite(yaw_rate):
            raise ValueError("Invalid IMU yaw-rate measurement")
        if abs(heading_error) > self.MAX_HEADING_ERROR_RAD:
            raise RuntimeError("Straight task exceeded maximum heading error")

        steer = (self.HEADING_KP * heading_error -
                 self.YAW_DAMPING * yaw_rate -
                 self.travel_sign * self.CROSS_TRACK_KP * self.local_y_m)
        steer = max(-self.MAX_STEER_RAD_S,
                    min(self.MAX_STEER_RAD_S, steer))

        # This robot's motor convention is negative=forward, positive=reverse.
        # Differential yaw response is determined by the left/right speed
        # difference in either direction; only the common-mode request flips.
        base_request = -self.travel_sign * speed
        left_request = base_request + steer
        right_request = base_request - steer

        if self.travel_sign > 0:
            # Forward-only saturation: both wheel requests remain <= 0.
            left_request = max(-self.max_forward_speed_rad_s,
                               min(0.0, left_request))
            right_request = max(-self.max_forward_speed_rad_s,
                                min(0.0, right_request))
        else:
            # Reverse-only saturation: both wheel requests remain >= 0.
            left_request = max(0.0, min(self.max_forward_speed_rad_s,
                                        left_request))
            right_request = max(0.0, min(self.max_forward_speed_rad_s,
                                         right_request))

        self.left_data.velocity_setpoint = left_request
        self.right_data.velocity_setpoint = right_request

    def _begin_settle(self):
        self.left_data.velocity_setpoint = 0.0
        self.right_data.velocity_setpoint = 0.0
        self.settle_start_ms = ticks_ms()
        self.settle_count = 0
        self.state = self.S_SETTLE

    def _verify_gps_endpoint(self):
        if not self.gps.shared.gps_valid:
            raise RuntimeError("GPS became invalid before endpoint verification")
        gps_x = float(self.gps.x_m)
        gps_y = float(self.gps.y_m)
        if not self._finite(gps_x) or not self._finite(gps_y):
            raise RuntimeError("GPS returned a non-finite endpoint")
        dx = gps_x - self.target_gps_x_m
        dy = gps_y - self.target_gps_y_m
        self.gps_endpoint_error_mm = 1000.0 * math.sqrt(dx * dx + dy * dy)
        if self.gps_endpoint_error_mm > self.GPS_VERIFY_RADIUS_MM:
            raise RuntimeError(
                "GPS endpoint error %.1f mm exceeds %.1f mm radius" %
                (self.gps_endpoint_error_mm, self.GPS_VERIFY_RADIUS_MM)
            )
        self._complete()

    def _release(self):
        self.go = False
        self.left_data.velocity_setpoint = 0.0
        self.right_data.velocity_setpoint = 0.0
        self.running = False
        if self.shared is not None:
            self.shared.complete_task("straight")

    def _fail(self, reason):
        self.error = str(reason)
        self.stop_reason = "error"
        if self.shared is not None:
            self.shared.last_task_error = ("straight", self.error)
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
        """Run one odometry/control/settle pass without blocking cotask."""
        if not self.running:
            return self.state
        try:
            now = ticks_ms()
            if ticks_diff(now, self.start_ms) > self.timeout_ms:
                raise RuntimeError("Straight maneuver timed out")

            heading, relative_heading = self._update_local_odometry()
            if self.state == self.S_DRIVE:
                desired_m = self.desired_distance_mm / 1000.0
                stop_at_m = desired_m - self.allowable_error_mm / 1000.0
                if self.progress_m >= stop_at_m:
                    self._begin_settle()
                else:
                    self._drive_control(relative_heading)

            elif self.state == self.S_SETTLE:
                left_speed = abs(float(self.left_data.estimated_speed_rad_s))
                right_speed = abs(float(self.right_data.estimated_speed_rad_s))
                if (left_speed <= self.GPS_SETTLE_SPEED_RAD_S and
                        right_speed <= self.GPS_SETTLE_SPEED_RAD_S):
                    self.settle_count += 1
                else:
                    self.settle_count = 0

                settle_elapsed = ticks_diff(now, self.settle_start_ms)
                if self.settle_count >= self.GPS_SETTLE_SAMPLES:
                    self._verify_gps_endpoint()
                elif settle_elapsed > self.GPS_SETTLE_TIMEOUT_MS:
                    raise RuntimeError(
                        "Robot did not settle before GPS endpoint verification"
                    )
        except Exception as exc:
            self._fail(exc)
        return self.state

    def taskstraight_gen_fcn(self):
        while True:
            if (not self.running and self.shared is not None and
                    self.shared.is_task_requested("straight")):
                self.go = True
                try:
                    args = self.shared.get_requested_args("straight") or {}
                    self.start(**args)
                except Exception as exc:
                    self._fail("Invalid straight request: " + str(exc))
            if self.running:
                self.update()
            yield self.state
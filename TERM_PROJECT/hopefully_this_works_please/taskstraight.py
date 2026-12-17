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

    # Legacy relative moves use a final GPS sanity check.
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
        self.failure_wheel_data = None
        self.stop_reason = None
        self.completed = False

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

    def start(self, distance_mm=None, allowable_error_mm=10,
              max_forward_speed_rad_s=DEFAULT_MAX_FORWARD_SPEED_RAD_S,
              timeout_ms=None, backwards=False, target_map_mm=None):
        """Start a relative-distance move or drive to an absolute map point.

        ``backwards=True`` reverses the wheel setpoints while preserving the
        starting heading. For a map point, the tolerance is a GPS radius.
        """
        allowable_error_mm = float(allowable_error_mm)
        max_forward_speed_rad_s = abs(float(max_forward_speed_rad_s))
        if not self._finite(allowable_error_mm) or allowable_error_mm < 0:
            raise ValueError("Allowable error must be finite and nonnegative")
        if not self.gps.shared.gps_valid:
            raise RuntimeError("GPS position is not valid at straight-task start")

        start_x, start_y = self.gps.get_coordinates()
        gps_heading = self.gps.shared.heading_rad
        travel_sign = -1 if backwards else 1
        map_y_sign = getattr(self.gps, "map_y_sign", 1)
        if target_map_mm is not None:
            if distance_mm is not None or allowable_error_mm <= 0:
                raise ValueError("A GPS target requires a positive radius and no relative distance")
            target_x = float(target_map_mm[0]) / 1000
            target_y = float(target_map_mm[1]) / 1000
            dx = (target_x - start_x) * 1000
            dy = map_y_sign * (target_y - start_y) * 1000
            distance_mm = travel_sign * (dx * math.cos(gps_heading) +
                                         dy * math.sin(gps_heading))
            cross_mm = dy * math.cos(gps_heading) - dx * math.sin(gps_heading)
            if abs(cross_mm) >= allowable_error_mm:
                raise ValueError("GPS target is outside the straight travel corridor")
        else:
            distance_mm = float(distance_mm)
            signed_m = travel_sign * distance_mm / 1000
            target_x = start_x + signed_m * math.cos(gps_heading)
            target_y = start_y + signed_m * map_y_sign * math.sin(gps_heading)

        if not self._finite(distance_mm) or distance_mm <= 0:
            raise ValueError("Straight distance must be finite and positive")
        if target_map_mm is None and allowable_error_mm >= distance_mm:
            raise ValueError("Allowable error must be less than the relative distance")
        if (not self._finite(max_forward_speed_rad_s) or
                max_forward_speed_rad_s <= 0):
            raise ValueError("Maximum forward speed must be positive")
        if self.running:
            raise RuntimeError("Straight task is already running")
        if timeout_ms is not None and int(timeout_ms) <= 0:
            raise ValueError("Straight-task timeout must be positive")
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
        self.travel_sign = travel_sign
        self.use_map_target = target_map_mm is not None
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

        self.target_gps_x_m = target_x
        self.target_gps_y_m = target_y

        self.local_x_m = 0.0
        self.local_y_m = 0.0
        self.progress_m = 0.0
        self.gps_endpoint_error_mm = None
        self.settle_start_ms = 0
        self.settle_count = 0
        self.error = None
        self.failure_wheel_data = None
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
        # Progress toward the endpoint is positive in either direction.
        self.progress_m = self.travel_sign * self.local_x_m
        return relative_heading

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

        # Reverse travel flips common speed; differential steering keeps its sign.
        base_request = -self.travel_sign * speed
        left_request = base_request + steer
        right_request = base_request - steer

        if self.travel_sign > 0:
            left_request = max(-self.max_forward_speed_rad_s,
                               min(0.0, left_request))
            right_request = max(-self.max_forward_speed_rad_s,
                                min(0.0, right_request))
        else:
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

    def _gps_error_mm(self):
        if not self.gps.shared.gps_valid:
            raise RuntimeError("GPS became invalid before endpoint verification")
        gps_x, gps_y = self.gps.get_coordinates()
        if not self._finite(gps_x) or not self._finite(gps_y):
            raise RuntimeError("GPS returned a non-finite endpoint")
        dx = gps_x - self.target_gps_x_m
        dy = gps_y - self.target_gps_y_m
        return 1000.0 * math.sqrt(dx * dx + dy * dy)

    def _verify_gps_endpoint(self):
        self.gps_endpoint_error_mm = self._gps_error_mm()
        radius_mm = self.allowable_error_mm if self.use_map_target else self.GPS_VERIFY_RADIUS_MM
        if self.gps_endpoint_error_mm > radius_mm:
            raise RuntimeError(
                "GPS endpoint error %.1f mm exceeds %.1f mm radius" %
                (self.gps_endpoint_error_mm, radius_mm)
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
        try:
            if self.running:
                left = self.left_data
                right = self.right_data
                self.failure_wheel_data = (
                    left.velocity_setpoint, right.velocity_setpoint,
                    getattr(left, "measured_speed_rad_s", 0.0),
                    getattr(right, "measured_speed_rad_s", 0.0),
                    left.estimated_speed_rad_s, right.estimated_speed_rad_s,
                    getattr(left, "limited_voltage_V", 0.0),
                    getattr(right, "limited_voltage_V", 0.0),
                )
        finally:
            self._release()
            self.state = self.S_ERROR
        self.error = str(reason)
        self.stop_reason = "error"
        if self.shared is not None:
            self.shared.last_task_error = ("straight", self.error)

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

            relative_heading = self._update_local_odometry()
            if self.state == self.S_DRIVE:
                desired_m = self.desired_distance_mm / 1000.0
                tolerance_m = self.allowable_error_mm / 1000.0
                if self.use_map_target:
                    reached = self._gps_error_mm() <= self.allowable_error_mm
                    if not reached and self.progress_m > desired_m + tolerance_m:
                        raise RuntimeError("Passed the GPS target outside its stopping radius")
                else:
                    reached = self.progress_m >= desired_m - tolerance_m
                if reached:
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

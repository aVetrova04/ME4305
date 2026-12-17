"""Hold heading while driving to an endpoint published by GPS."""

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
    MAX_STEER_FRACTION = 0.45
    MAX_HEADING_ERROR_RAD = math.radians(45.0)
    OPPOSITE_FEEDBACK_RAD_S = 0.8
    OPPOSITE_FEEDBACK_SAMPLES = 5
    OVERSPEED_MARGIN_RAD_S = 2.0
    OVERSPEED_SAMPLES = 3

    GPS_SETTLE_TIMEOUT_MS = 700
    GPS_SETTLE_SPEED_RAD_S = 0.35
    GPS_SETTLE_SAMPLES = 4
    STOP_LOOKAHEAD_S = 0.12
    MIN_TIMEOUT_MS = 8000
    TIMEOUT_MS_PER_MM = 25

    def __init__(self, gps, left_data, right_data, shared):
        self.left_data = left_data
        self.right_data = right_data
        self.gps = gps
        self.shared = shared
        self.running = False
        self.state = self.S_WAIT
        self.error = None
        self.stop_reason = None
        self.completed = False

    @staticmethod
    def _wrap_pi(angle):
        return (angle + math.pi) % (2.0 * math.pi) - math.pi

    def start(self, distance_mm=None, allowable_error_mm=10,
              max_forward_speed_rad_s=DEFAULT_MAX_FORWARD_SPEED_RAD_S,
              timeout_ms=None, backwards=False, target_map_mm=None,
              until_wall=False):
        """Start a relative-distance move or drive to an absolute map point.

        ``backwards=True`` reverses the wheel setpoints while preserving the
        starting heading. For a map point, the tolerance is a GPS radius.
        """
        allowable_error_mm = float(allowable_error_mm)
        max_forward_speed_rad_s = abs(float(max_forward_speed_rad_s))
        if not math.isfinite(allowable_error_mm) or allowable_error_mm <= 0:
            raise ValueError("Allowable error must be finite and positive")
        if not self.gps.shared.gps_valid:
            raise RuntimeError("GPS position is not valid at straight-task start")

        start_x, start_y = self.gps.get_coordinates()
        gps_heading = self.gps.shared.heading_rad
        travel_sign = -1 if backwards else 1
        track_x = math.cos(gps_heading)
        track_y = math.sin(gps_heading)
        if target_map_mm is not None:
            if distance_mm is not None:
                raise ValueError("Specify one GPS target or relative distance")
            target_x = float(target_map_mm[0]) / 1000
            target_y = float(target_map_mm[1]) / 1000
            dx = (target_x - start_x) * 1000
            dy = (target_y - start_y) * 1000
            distance_mm = travel_sign * (dx * track_x + dy * track_y)
            cross_mm = dy * track_x - dx * track_y
            if abs(cross_mm) >= allowable_error_mm:
                raise ValueError("GPS target is outside the straight travel corridor")
        else:
            distance_mm = float(distance_mm)
            signed_m = travel_sign * distance_mm / 1000
            target_x = start_x + signed_m * track_x
            target_y = start_y + signed_m * track_y

        if not math.isfinite(distance_mm) or distance_mm <= 0:
            raise ValueError("Straight distance must be finite and positive")
        if target_map_mm is None and allowable_error_mm >= distance_mm:
            raise ValueError("Allowable error must be less than the relative distance")
        if (not math.isfinite(max_forward_speed_rad_s) or
                max_forward_speed_rad_s <= 0):
            raise ValueError("Maximum forward speed must be positive")
        if self.running:
            raise RuntimeError("Straight task is already running")
        if timeout_ms is not None and int(timeout_ms) <= 0:
            raise ValueError("Straight-task timeout must be positive")
        if not self.shared.begin_task("straight"):
            raise RuntimeError("Another behavior owns the wheel requests")

        self.allowable_error_mm = allowable_error_mm
        self.max_forward_speed_rad_s = max_forward_speed_rad_s
        self.travel_sign = travel_sign
        self.until_wall = until_wall
        self.timeout_ms = (int(timeout_ms) if timeout_ms is not None else
                           max(self.MIN_TIMEOUT_MS, int(distance_mm * self.TIMEOUT_MS_PER_MM)))
        self.start_ms = ticks_ms()
        self.start_heading = gps_heading
        self.target_gps_x_m = target_x
        self.target_gps_y_m = target_y
        self.track_x, self.track_y = track_x, track_y
        self.settle_start_ms = 0
        self.settle_count = 0
        self.error = None
        self.stop_reason = None
        self.completed = False
        self.running = True
        self.state = self.S_DRIVE
        self.left_opposite_samples = 0
        self.right_opposite_samples = 0
        self.overspeed_samples = 0
        self.left_data.drive_in_request_direction = True
        self.right_data.drive_in_request_direction = True
        self._zero_wheel_requests()

    def _drive_control(self, remaining_m, cross_track_m):
        speed = self.max_forward_speed_rad_s if self.until_wall else (
            self.MIN_FORWARD_SPEED_RAD_S + self.DISTANCE_KP * remaining_m
        )
        speed = min(self.max_forward_speed_rad_s, max(self.MIN_FORWARD_SPEED_RAD_S, speed))

        # Hold the starting heading and correct accumulated cross-track drift.
        heading_error = self._wrap_pi(self.start_heading - self.shared.heading_rad)
        yaw_rate = self.gps.yaw_rate_rad_s()
        if not math.isfinite(yaw_rate):
            raise ValueError("Invalid IMU yaw-rate measurement")
        if abs(heading_error) > self.MAX_HEADING_ERROR_RAD:
            raise RuntimeError("Straight task exceeded maximum heading error")

        steer = (self.HEADING_KP * heading_error -
                 self.YAW_DAMPING * yaw_rate -
                 self.travel_sign * self.CROSS_TRACK_KP * cross_track_m)
        # Preserve both wheel requests through a steering correction.
        steer_limit = min(self.MAX_STEER_RAD_S, speed * self.MAX_STEER_FRACTION)
        steer = max(-steer_limit, min(steer_limit, steer))
        scale = min(1.0, self.max_forward_speed_rad_s / (speed + abs(steer)))
        common = self.gps.forward_sign * self.travel_sign * speed * scale
        differential = -self.gps.forward_sign * steer * scale
        self.left_data.velocity_setpoint = common + differential
        self.right_data.velocity_setpoint = common - differential

    def _check_wheel_direction(self, name, wheel, samples):
        request = wheel.velocity_setpoint
        speed = wheel.measured_speed_rad_s
        voltage = wheel.limited_voltage_V
        # Count opposing motion only while PWM is driving in the requested direction.
        if (request * voltage > 0.0 and request * speed < 0.0 and
                abs(speed) >= self.OPPOSITE_FEEDBACK_RAD_S):
            samples += 1
            if samples >= self.OPPOSITE_FEEDBACK_SAMPLES:
                raise RuntimeError(name + " wheel feedback opposes its command. "
                                   "Check motor direction and encoder polarity.")
            return samples
        return 0

    def _check_wheel_overspeed(self):
        left_speed = self.left_data.measured_speed_rad_s
        right_speed = self.right_data.measured_speed_rad_s
        ceiling = self.max_forward_speed_rad_s + self.OVERSPEED_MARGIN_RAD_S
        direction = self.gps.forward_sign * self.travel_sign
        if max(direction * left_speed, direction * right_speed) <= ceiling:
            self.overspeed_samples = 0
            return
        self.overspeed_samples += 1
        if self.overspeed_samples >= self.OVERSPEED_SAMPLES:
            raise RuntimeError("Straight wheel overspeed (L %.2f, R %.2f rad/s)"
                               % (left_speed, right_speed))

    def _zero_wheel_requests(self, brake=False):
        for wheel in (self.left_data, self.right_data):
            wheel.velocity_setpoint = 0.0
            wheel.brake_at_zero = brake

    def _begin_settle(self):
        self._zero_wheel_requests(brake=True)
        self.settle_start_ms = ticks_ms()
        self.settle_count = 0
        self.state = self.S_SETTLE

    def _gps_delta_m(self):
        if not self.gps.shared.gps_valid:
            raise RuntimeError("GPS became invalid before endpoint verification")
        gps_x, gps_y = self.gps.get_coordinates()
        if not math.isfinite(gps_x) or not math.isfinite(gps_y):
            raise RuntimeError("GPS returned a non-finite endpoint")
        return self.target_gps_x_m - gps_x, self.target_gps_y_m - gps_y

    def _gps_stop_lead_m(self, tolerance_m):
        mean_speed = 0.5 * (self.left_data.measured_speed_rad_s +
                            self.right_data.measured_speed_rad_s)
        travel_speed = self.gps.forward_sign * self.travel_sign * mean_speed * self.gps.wheel_radius_m
        return min(0.75 * tolerance_m,
                   max(0.001, travel_speed * self.STOP_LOOKAHEAD_S))

    def _verify_gps_endpoint(self):
        dx, dy = self._gps_delta_m()
        self.gps_endpoint_error_mm = 1000.0 * math.sqrt(dx * dx + dy * dy)
        radius_mm = self.allowable_error_mm
        if self.gps_endpoint_error_mm > radius_mm:
            raise RuntimeError(
                "GPS endpoint error %.1f mm exceeds %.1f mm radius" %
                (self.gps_endpoint_error_mm, radius_mm)
            )
        self._complete()

    def _release(self):
        self._zero_wheel_requests()
        self.left_data.drive_in_request_direction = False
        self.right_data.drive_in_request_direction = False
        self.running = False
        if self.shared is not None:
            self.shared.complete_task("straight")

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
        """Run one odometry/control/settle pass without blocking cotask."""
        if not self.running:
            return self.state
        try:
            now = ticks_ms()
            if ticks_diff(now, self.start_ms) > self.timeout_ms:
                raise RuntimeError("Straight maneuver timed out")

            if self.state == self.S_DRIVE:
                self._check_wheel_overspeed()
                self.left_opposite_samples = self._check_wheel_direction(
                    "Left", self.left_data, self.left_opposite_samples)
                self.right_opposite_samples = self._check_wheel_direction(
                    "Right", self.right_data, self.right_opposite_samples)
                tolerance_m = self.allowable_error_mm / 1000.0
                dx, dy = self._gps_delta_m()
                remaining_m = self.travel_sign * (dx * self.track_x + dy * self.track_y)
                cross_track_m = dx * self.track_y - dy * self.track_x
                if self.until_wall and remaining_m <= 0:
                    raise RuntimeError("No bumper contact within wall approach distance")
                in_radius = dx * dx + dy * dy <= tolerance_m * tolerance_m
                if remaining_m <= 0 and not in_radius:
                    raise RuntimeError("Passed the GPS target outside its stopping radius")
                if not self.until_wall and in_radius and remaining_m <= self._gps_stop_lead_m(tolerance_m):
                    self._begin_settle()
                else:
                    self._drive_control(remaining_m, cross_track_m)

            elif self.state == self.S_SETTLE:
                peak_speed = max(abs(self.left_data.measured_speed_rad_s),
                                 abs(self.right_data.measured_speed_rad_s),
                                 abs(self.left_data.estimated_speed_rad_s),
                                 abs(self.right_data.estimated_speed_rad_s))
                if peak_speed <= self.GPS_SETTLE_SPEED_RAD_S:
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
                try:
                    args = self.shared.get_requested_args("straight") or {}
                    self.start(**args)
                except Exception as exc:
                    self._fail("Invalid straight request: " + str(exc))
            if self.running:
                self.update()
            yield self.state

"""One steering task for tape following and the CP0 lane change."""

from math import cos, isfinite, pi, sin
from time import ticks_ms, ticks_diff
from tasktape import TaskTape


class TaskIMU(TaskTape):
    FOLLOW_START = 1
    DEPART = 2
    TURN_BACK = 3

    LANE_DIRECTION = -1       # The CP1 tape is on the right at launch.
    LANE_SPEED_RAD_S = 4.0
    DEPART_AFTER_MS = 800
    TURN_BACK_AT_M = 0.100
    MANEUVER_TIMEOUT_MS = 8500
    MAP_LANE_TIMEOUT_MS = 16_000
    MAP_TURN_BACK_LEAD_M = 0.16 #.12 prev
    MAP_CAPTURE_TOL_M = 0.025
    YAW_RATE_RAD_S = 0.5
    YAW_KP = 2.0
    LANE_HEADING_KP = 4.0
    MAX_YAW_CORRECTION = 1.5
    DEPART_HEADING_RAD = 0.80
    APPROACH_HEADING_RAD = 0.24
    SEARCH_OUTER_M = 0.212   # The CP1 tape is 200 mm from the launch tape.
    SEARCH_INNER_M = 0.160
    WHITE_CONFIRM_SAMPLES = 3
    TARGET_REACQUIRE_MIN_M = 0.13
    TARGET_PEAK_WITHOUT_WHITE = 0.20
    TARGET_ALIGN_MAX_RAD = 0.35
    TARGET_CONFIRM_SAMPLES = 3
    LAUNCH_HEADING_LIMIT_RAD = 0.15
    WRONG_DEPARTURE_RAD = 0.09
    LAUNCH_LANE_HEADING_GAIN = 1.25
    LAUNCH_LANE_TRIM_RAD_S = 0.35
    LAUNCH_LANE_HEADING_LIMIT_RAD = 0.55
    LAUNCH_LANE_CROSS_TRACK_LIMIT_M = 0.075


    def start(self, lane_change=False, lane_direction=LANE_DIRECTION, depart_at_mm=None,
              reacquire_at_y_mm=None, centroid_deadband_mm=TaskTape.CENTROID_DEADBAND_MM,
              cruise_rad_s=None, hold_launch_heading_until_x_mm=None):
        if self.running or lane_direction not in (-1, 1):
            raise ValueError("Invalid line-follow request")
        if not isfinite(centroid_deadband_mm) or centroid_deadband_mm < 0:
            raise ValueError("Invalid line-follow deadband")
        if cruise_rad_s is None:
            cruise_rad_s = self.LANE_SPEED_RAD_S if lane_change else self.CRUISE_RAD_S
        if not isfinite(cruise_rad_s) or cruise_rad_s <= 0:
            raise ValueError("Invalid line-follow cruise speed")
        self.depart_gate_m = None
        self.reacquire_y_m = None
        self.lane_capture_m = None
        self.hold_launch_heading_until_x_m = None
        if hold_launch_heading_until_x_mm is not None:
            if (not lane_change or depart_at_mm is None or reacquire_at_y_mm is None or
                    not isfinite(hold_launch_heading_until_x_mm)):
                raise ValueError("Launch heading hold requires a mapped lane change")
            self.hold_launch_heading_until_x_m = hold_launch_heading_until_x_mm / 1000
        if reacquire_at_y_mm is not None:
            if not lane_change or not isfinite(reacquire_at_y_mm):
                raise ValueError("Invalid map Y for lane reacquisition")
            self.reacquire_y_m = reacquire_at_y_mm / 1000
        if depart_at_mm is not None:
            if not lane_change:
                raise ValueError("Departure waypoint requires a lane change")
            x_mm, y_mm = depart_at_mm
            if not isfinite(x_mm) or not isfinite(y_mm):
                raise ValueError("Invalid lane departure waypoint")
            heading = self.shared.heading_rad
            self.depart_axis_x, self.depart_axis_y = cos(heading), sin(heading)
            self.depart_gate_m = (x_mm * self.depart_axis_x + y_mm * self.depart_axis_y) / 1000
            self.launch_heading = heading
            if self._ready_to_depart(ticks_ms()):
                raise ValueError("Lane departure point must be ahead of launch")
        if not self.shared.begin_task("imu"):
            raise RuntimeError("Another behavior owns the wheel requests")
        self.running = True
        self.centroid_deadband_mm = centroid_deadband_mm
        self.error = None
        self.stop_reason = None
        self.on_line = False
        self.lane_direction = lane_direction
        self.start_ms = ticks_ms()
        self.cruise_speed = cruise_rad_s
        self.base_speed = self.cruise_speed
        self.filtered_centroid = None
        self.filtered_yaw_rate = 0.0
        self.previous_correction = 0.0
        self.last_seen_centroid = None
        self.loss_started_ms = None
        self.reacquire_samples = 0
        self.edge_demand = 0.0
        self.normal_slew = 0.0 if lane_change else self.WHEEL_SLEW_RAD_S2
        self.sensor.centroid_mm = None
        self.sensor.robust_centroid = not lane_change or depart_at_mm is not None
        self.state = self.FOLLOW_START if lane_change else self.FOLLOW_TARGET
        for wheel in self.wheels:
            wheel.brake_at_zero = True
            wheel.drive_in_request_direction = True
        if not lane_change or depart_at_mm is not None:
            self._use_tape_tracking_feedback()

    def _ready_to_depart(self, now):
        if self.depart_gate_m is None:
            return ticks_diff(now, self.start_ms) >= self.DEPART_AFTER_MS
        x, y = self.gps.get_coordinates()
        return x * self.depart_axis_x + y * self.depart_axis_y >= self.depart_gate_m


    def read_stopped_tape(self):
        """Check for tape during the GPS handoff without requesting motion."""
        self.sensor.robust_centroid = True
        return self.sensor.update() is not None and self.sensor.peak_weight >= 0.20


    def _steer_forward(self, correction):
        correction = max(-self.MAX_YAW_CORRECTION, min(self.MAX_YAW_CORRECTION, correction))
        self.left_data.velocity_setpoint = min(0.0, -self.base_speed + correction)
        self.right_data.velocity_setpoint = min(0.0, -self.base_speed - correction)

    def _launch_straight(self):
        error = (self.launch_heading - self.shared.heading_rad + pi) % (2 * pi) - pi
        if abs(error) > self.LAUNCH_HEADING_LIMIT_RAD:
            raise RuntimeError("Launch heading drifted before the lane change")
        self._steer_forward(self.LANE_HEADING_KP * error)

    def _lane_step(self, now, centroid):
        dt_ms = ticks_diff(now, self.previous_ms)
        if dt_ms <= 0 or dt_ms > 200:
            raise RuntimeError("Missed lane-change steering deadline")
        self.previous_ms = now
        relative_heading = (self.gps.heading_rad() - self.heading_start + pi) % (2 * pi) - pi
        if self.reacquire_y_m is None:
            forward_speed = 0.5 * self.gps.forward_sign * self.gps.wheel_radius_m * (
                self.left_data.measured_speed_rad_s + self.right_data.measured_speed_rad_s
            )
            self.y_estimate_m += forward_speed * sin(relative_heading) * dt_ms / 1000
            lateral_travel = self.lane_direction * self.y_estimate_m
            in_capture_band = lateral_travel >= self.TARGET_REACQUIRE_MIN_M
        else:
            map_y = self.shared.y_m
            lateral_travel = self.map_y_direction * (map_y - self.depart_y_m)
            in_capture_band = abs(self.reacquire_y_m - map_y) <= self.MAP_CAPTURE_TOL_M
        self.lane_lateral_m = lateral_travel
        self.lane_heading_rad = relative_heading
        if ticks_diff(now, self.turn_start_ms) >= self.lane_timeout_ms:
            phase = "departure" if self.state == self.DEPART else (
                "return scan" if self.return_scan else "target approach")
            raise RuntimeError("Lane tape not acquired during %s: lateral %.0f mm, heading %.1f deg, cleared %s, QTR peak %.2f" %
                               (phase, 1000 * lateral_travel, relative_heading * 180 / pi,
                                self.cleared_start_line, self.search_peak))

        if not self.cleared_start_line:
            self.white_count = self.white_count + 1 if centroid is None else 0
            self.cleared_start_line = self.white_count >= self.WHITE_CONFIRM_SAMPLES
        if self.state == self.DEPART and lateral_travel >= self.turn_back_at_m:
            self.state = self.TURN_BACK

        in_capture_zone = self.state == self.TURN_BACK and in_capture_band
        if in_capture_zone:
            self.search_peak = max(self.search_peak, self.sensor.peak_weight)

        # GPS separation can establish that the launch tape is behind us
        # even when weak reflections prevented a clean white interval.
        separated = self.cleared_start_line or (
            self.reacquire_y_m is not None and lateral_travel >= self.TARGET_REACQUIRE_MIN_M
            and self.sensor.peak_weight >= self.TARGET_PEAK_WITHOUT_WHITE
        )
        if (in_capture_zone and separated and
                abs(relative_heading) <= self.TARGET_ALIGN_MAX_RAD and centroid is not None):
            self.target_count += 1
        else:
            self.target_count = 0

        if self.target_count >= self.TARGET_CONFIRM_SAMPLES:
            self.state = self.FOLLOW_TARGET
            self.lane_capture_m = self.gps.get_coordinates()
            self.filtered_centroid = centroid
            self.filtered_yaw_rate = self.gps.yaw_rate_rad_s()
            self.previous_correction = self.edge_demand = 0.0
            self.loss_started_ms = None
            self.reacquire_samples = 0
            self._use_tape_tracking_feedback()
            self._follow_sample(centroid, now)
            return

        if self.state == self.DEPART:
            if self.lane_direction * relative_heading < -self.WRONG_DEPARTURE_RAD:
                raise RuntimeError("Lane departure heading moved opposite to the requested turn")
            # Keep the departure bias in the requested direction even if
            # the gyro transiently reports a yaw rate with the opposite sign.
            remaining = max(0.0, self.DEPART_HEADING_RAD - self.lane_direction * relative_heading)
            self._steer_forward(self.lane_direction * min(1.0, self.LANE_HEADING_KP * remaining))
            return
        elif self.target_count:
            desired_heading = 0.0
        else:
            # Scan across the expected lane, then make one shallow return
            # pass if the first crossing did not yield a usable centroid.
            if lateral_travel >= self.search_outer_m:
                self.return_scan = True
            if self.return_scan and lateral_travel <= self.search_inner_m:
                raise RuntimeError("Lane tape missed on both passes: lateral %.0f mm, cleared %s, QTR peak %.2f" %
                                   (1000 * lateral_travel, self.cleared_start_line, self.search_peak))
            direction = -self.lane_direction if self.return_scan else self.lane_direction
            desired_heading = direction * self.APPROACH_HEADING_RAD
        rate = self.LANE_HEADING_KP * (desired_heading - relative_heading)
        rate = max(-self.YAW_RATE_RAD_S, min(self.YAW_RATE_RAD_S, rate))
        self._steer_forward(self.YAW_KP * (rate - self.gps.yaw_rate_rad_s()))

    def _follow_sample(self, centroid, now):
        hold = self.hold_launch_heading_until_x_m
        if self.state != self.FOLLOW_TARGET or hold is None or self.shared.x_m >= hold:
            super()._follow_sample(centroid, now)
            return
        heading_error = (self.launch_heading - self.shared.heading_rad + pi) % (2 * pi) - pi
        if (abs(heading_error) > self.LAUNCH_LANE_HEADING_LIMIT_RAD or
                abs(self.shared.y_m - self.reacquire_y_m) > self.LAUNCH_LANE_CROSS_TRACK_LIMIT_M):
            raise RuntimeError("Left the straight CP1 tape approach: map Y %.1f mm, heading error %.1f deg" %
                               (1000 * self.shared.y_m, heading_error * 180 / pi))
        super()._follow_sample(centroid, now)
        if self.on_line:
            limit = self.LAUNCH_LANE_TRIM_RAD_S
            trim = max(-limit, min(limit, self.LAUNCH_LANE_HEADING_GAIN * heading_error))
            self.left_data.velocity_setpoint = min(0.0, self.left_data.velocity_setpoint + trim)
            self.right_data.velocity_setpoint = min(0.0, self.right_data.velocity_setpoint - trim)

    def update(self):
        if not self.running:
            return
        try:
            now = ticks_ms()
            centroid = self.sensor.update()
            if self.state == self.FOLLOW_START:
                ready = self._ready_to_depart(now)
                if not ready and self.depart_gate_m is not None:
                    self._launch_straight()
                elif ready and (centroid is not None or self.depart_gate_m is not None):
                    if centroid is None:
                        raise RuntimeError("Launch tape missing at GPS departure point")
                    self.state = self.DEPART
                    self.heading_start = self.gps.heading_rad()
                    self.turn_back_at_m = self.TURN_BACK_AT_M
                    self.search_outer_m = self.SEARCH_OUTER_M
                    self.search_inner_m = self.SEARCH_INNER_M
                    self.lane_timeout_ms = self.MANEUVER_TIMEOUT_MS
                    if self.reacquire_y_m is not None:
                        self.depart_y_m = self.shared.y_m
                        self.map_y_direction = self.lane_direction if cos(self.shared.heading_rad) >= 0 else -self.lane_direction
                        offset = self.map_y_direction * (self.reacquire_y_m - self.depart_y_m)
                        if offset <= self.MAP_CAPTURE_TOL_M:
                            raise ValueError("Lane target Y must be on the departure side of the launch tape")
                        self.turn_back_at_m = max(0.0, offset - self.MAP_TURN_BACK_LEAD_M)
                        self.search_outer_m = offset + 0.012
                        self.search_inner_m = offset - self.MAP_CAPTURE_TOL_M
                        self.lane_timeout_ms = self.MAP_LANE_TIMEOUT_MS
                    self.y_estimate_m = 0.0
                    self.lane_lateral_m = self.lane_heading_rad = self.search_peak = 0.0
                    self.return_scan = False
                    self.turn_start_ms = self.previous_ms = now
                    self.white_count = self.target_count = 0
                    self.cleared_start_line = self.on_line = False
                    self.sensor.robust_centroid = True
                    self.sensor.centroid_mm = None
                    self._steer_forward(self.lane_direction)
                else:
                    self._follow_sample(centroid, now)
            elif self.state == self.FOLLOW_TARGET:
                self._follow_sample(centroid, now)
            else:
                self._lane_step(now, centroid)
        except Exception as exc:
            self.error = str(exc)
            self.stop("error")

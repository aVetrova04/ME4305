"""One steering task for tape following and the CP0 lane change."""

from math import isfinite, pi, sin
from time import ticks_ms, ticks_diff


class TaskIMU:
    IDLE = 0
    FOLLOW_START = 1
    DEPART = 2
    TURN_BACK = 3
    FOLLOW_TARGET = 4
    DONE = 5

    LANE_DIRECTION = -1       # The CP1 tape is on the right at launch.
    LANE_SPEED_RAD_S = 4.0
    CRUISE_RAD_S = 8.0
    KP_LINE = -0.065
    MAX_CORRECTION_RAD_S = 1.2
    YAW_DAMPING = 0.20
    LINE_MOTOR_KI = 0.018
    WHEEL_SLEW_RAD_S2 = 6.0
    DEPART_AFTER_MS = 800
    TURN_BACK_AT_M = 0.100
    MANEUVER_TIMEOUT_MS = 8500
    YAW_RATE_RAD_S = 0.5
    YAW_KP = 2.0
    MAX_YAW_CORRECTION = 1.5
    WHITE_MAX_TOTAL_WEIGHT = 0.20
    WHITE_CONFIRM_SAMPLES = 3
    TARGET_MIN_TOTAL_WEIGHT = 0.50
    TARGET_REACQUIRE_MIN_M = 0.16
    TARGET_ALIGN_MAX_RAD = 0.35
    TARGET_CONFIRM_SAMPLES = 3
    EDGE_MM = 8.0
    SEARCH_MS = 420
    CENTER_LOSS_MS = 120
    SEARCH_WHEEL_RAD_S = 1.35
    TIGHT_BEND_SPEED_RAD_S = 1.0

    def __init__(self, gps, sensor, left_data, right_data, shared):
        self.gps = gps
        self.sensor = sensor
        self.left_data = left_data
        self.right_data = right_data
        self.wheels = left_data, right_data
        self.shared = shared
        self.wheel_ki = left_data.ki, right_data.ki
        self.wheel_slew = left_data.velocity_slew_rad_s2, right_data.velocity_slew_rad_s2
        self.state = self.IDLE
        self.running = False
        self.on_line = False
        self.stop_reason = None
        self.error = None
        self.kp_line = self.KP_LINE
        self.max_correction = self.MAX_CORRECTION_RAD_S
        self.yaw_damping = self.YAW_DAMPING

    def start(self, lane_change=False, lane_direction=LANE_DIRECTION):
        if self.running or lane_direction not in (-1, 1):
            raise ValueError("Invalid line-follow request")
        if not self.shared.begin_task("imu"):
            raise RuntimeError("Another behavior owns the wheel requests")
        self.running = True
        self.error = None
        self.stop_reason = None
        self.on_line = False
        self.lane_direction = lane_direction
        self.start_ms = ticks_ms()
        self.base_speed = self.LANE_SPEED_RAD_S if lane_change else self.CRUISE_RAD_S
        self.filtered_centroid = None
        self.filtered_yaw_rate = 0.0
        self.previous_correction = 0.0
        self.last_seen_centroid = None
        self.loss_started_ms = None
        self.reacquire_samples = 0
        self.edge_demand = 0.0
        self.normal_slew = 0.0 if lane_change else self.WHEEL_SLEW_RAD_S2
        self.sensor.centroid_mm = None
        self.sensor.robust_centroid = not lane_change
        self.state = self.FOLLOW_START if lane_change else self.FOLLOW_TARGET
        for wheel in self.wheels:
            wheel.brake_at_zero = True
            wheel.drive_in_request_direction = True
        if not lane_change:
            self._use_tape_tracking_feedback()

    def _use_tape_tracking_feedback(self):
        self.normal_slew = self.WHEEL_SLEW_RAD_S2
        for wheel in self.wheels:
            wheel.ki = self.LINE_MOTOR_KI
            wheel.velocity_slew_rad_s2 = self.normal_slew
            # Preserve the filtered encoder feedback used to tune tape steering.
            # The observers still run for GPS dead reckoning.
            wheel.use_observer_feedback = False

    def stop(self, reason="operator", brake=False):
        self.running = False
        self.on_line = False
        self.state = self.DONE
        self.stop_reason = reason
        for index, wheel in enumerate(self.wheels):
            wheel.velocity_setpoint = 0.0
            wheel.brake_at_zero = brake
            wheel.drive_in_request_direction = False
            wheel.use_observer_feedback = True
            wheel.ki = self.wheel_ki[index]
            wheel.velocity_slew_rad_s2 = self.wheel_slew[index]
        self.shared.complete_task("imu")

    def _request_yaw_rate(self, desired_rate):
        correction = self.YAW_KP * (desired_rate - self.gps.yaw_rate_rad_s())
        correction = max(-self.MAX_YAW_CORRECTION, min(self.MAX_YAW_CORRECTION, correction))
        self.left_data.velocity_setpoint = min(0.0, -self.base_speed + correction)
        self.right_data.velocity_setpoint = min(0.0, -self.base_speed - correction)

    def _lane_step(self, now, centroid):
        if ticks_diff(now, self.turn_start_ms) >= self.MANEUVER_TIMEOUT_MS:
            raise RuntimeError("Lane-change tape was not acquired")
        weight = self.sensor.total_weight
        self.white_count = self.white_count + 1 if weight <= self.WHITE_MAX_TOTAL_WEIGHT else 0
        if self.white_count >= self.WHITE_CONFIRM_SAMPLES:
            self.cleared_start_line = True

        dt_ms = ticks_diff(now, self.previous_ms)
        if dt_ms <= 0 or dt_ms > 200:
            raise RuntimeError("Missed lane-change steering deadline")
        self.previous_ms = now
        relative_heading = (self.gps.heading_rad() - self.heading_start + pi) % (2 * pi) - pi
        forward_speed = 0.5 * self.gps.forward_sign * self.gps.wheel_radius_m * (
            self.left_data.measured_speed_rad_s + self.right_data.measured_speed_rad_s
        )
        self.y_estimate_m += forward_speed * sin(relative_heading) * dt_ms / 1000
        lateral_travel = self.lane_direction * self.y_estimate_m
        if self.state == self.DEPART and lateral_travel >= self.TURN_BACK_AT_M:
            self.state = self.TURN_BACK
        if (self.state == self.TURN_BACK and self.cleared_start_line and
                lateral_travel >= self.TARGET_REACQUIRE_MIN_M and
                abs(relative_heading) <= self.TARGET_ALIGN_MAX_RAD and
                centroid is not None and weight >= self.TARGET_MIN_TOTAL_WEIGHT):
            self.target_count += 1
        else:
            self.target_count = 0

        if self.target_count >= self.TARGET_CONFIRM_SAMPLES:
            self.state = self.FOLLOW_TARGET
            self.sensor.robust_centroid = True
            self._use_tape_tracking_feedback()
            self._follow_sample(centroid, now)
        else:
            direction = self.lane_direction if self.state == self.DEPART else -self.lane_direction
            self._request_yaw_rate(direction * self.YAW_RATE_RAD_S)

    def update(self):
        if not self.running:
            return
        try:
            now = ticks_ms()
            centroid = self.sensor.update()
            if self.state == self.FOLLOW_START:
                if ticks_diff(now, self.start_ms) >= self.DEPART_AFTER_MS:
                    self.state = self.DEPART
                    self.heading_start = self.gps.heading_rad()
                    self.y_estimate_m = 0.0
                    self.turn_start_ms = self.previous_ms = now
                    self.white_count = self.target_count = 0
                    self.cleared_start_line = self.on_line = False
                    self._request_yaw_rate(self.lane_direction * self.YAW_RATE_RAD_S)
                else:
                    self._follow_sample(centroid, now)
            elif self.state == self.FOLLOW_TARGET:
                self._follow_sample(centroid, now)
            else:
                self._lane_step(now, centroid)
        except Exception as exc:
            self.error = str(exc)
            self.stop("error")

    def taskimu_gen_fcn(self):
        while True:
            if not self.running and self.shared.is_task_requested("imu"):
                try:
                    self.start(**self.shared.get_requested_args("imu"))
                except Exception as exc:
                    self.error = str(exc)
                    self.stop("error")
            self.update()
            yield self.state

    def _smooth_requests(self, centroid):
        # At the 20 ms steering period, reject brief changes without holding
        # stale full steering through a bend.
        if self.filtered_centroid is None:
            self.filtered_centroid = centroid
            centroid_change = 0.0
        else:
            centroid_change = 0.4 * (centroid - self.filtered_centroid)
            self.filtered_centroid += centroid_change
        error = self.filtered_centroid
        deadband = 6.5
        error = max(0.0, error - deadband) + min(0.0, error + deadband)
        yaw_rate = self.gps.yaw_rate_rad_s()
        if not isfinite(yaw_rate):
            raise ValueError("Invalid IMU yaw rate during line follow")
        self.filtered_yaw_rate += 0.35 * (yaw_rate - self.filtered_yaw_rate)
        projected_offset = self.filtered_centroid + 2.0 * centroid_change
        offset_edge = (max(abs(centroid), abs(projected_offset)) - 2.9) / 5.0
        yaw_edge = (abs(self.filtered_yaw_rate) - 0.15) / 0.40
        edge = min(1.0, max(0.0, offset_edge, yaw_edge))
        # Enter bend speed promptly and return to cruise gradually.
        self.edge_demand += (0.65 if edge > self.edge_demand else 0.25) * (edge - self.edge_demand)
        # Slow on large tape offsets, retaining more relative steering authority.
        tight_bend_speed = min(0.55 * self.base_speed, self.TIGHT_BEND_SPEED_RAD_S)
        speed = self.base_speed - (self.base_speed - tight_bend_speed) * self.edge_demand
        correction = -self.kp_line * error * (1.0 + 0.85 * edge) * max(1.0, speed / 2.2)
        correction -= self.yaw_damping * self.filtered_yaw_rate
        self._set_curve_slew(max(edge, self.edge_demand))
        limit = min(self.max_correction, (0.60 + 0.28 * edge) * speed)
        correction = max(-limit, min(limit, correction))
        change = max(-0.16, min(0.16, correction - self.previous_correction))
        correction = max(-limit, min(limit, self.previous_correction + change))
        self.previous_correction = correction
        self.left_data.velocity_setpoint = -speed + correction
        self.right_data.velocity_setpoint = -speed - correction

    def _set_curve_slew(self, edge):
        if self.normal_slew:
            rate = self.normal_slew * (1.0 + 1.5 * edge)
            self.left_data.velocity_slew_rad_s2 = rate
            self.right_data.velocity_slew_rad_s2 = rate

    def _follow_sample(self, centroid, now):
        valid = centroid is not None
        if valid and self.loss_started_ms is None:
            self.on_line = True
            self.last_seen_centroid = centroid
            self._smooth_requests(centroid)
            return

        self.on_line = False
        if self.loss_started_ms is None:
            self.loss_started_ms = now
        last = self.last_seen_centroid
        at_edge = last is not None and abs(last) >= self.EDGE_MM
        timeout = self.SEARCH_MS if at_edge else self.CENTER_LOSS_MS
        if ticks_diff(now, self.loss_started_ms) >= timeout:
            self.error = "Tape not reacquired (last centroid %s mm, peak %s)" % (
                last, getattr(self.sensor, "peak_weight", None))
            self.stop("line_lost")
            return
        if valid:
            self.reacquire_samples += 1
            if self.reacquire_samples >= 2:
                self.loss_started_ms = None
                self.on_line = True
                self.last_seen_centroid = centroid
                self.filtered_centroid = centroid
                self.previous_correction = 0.0
                self._smooth_requests(centroid)
                return
        else:
            self.reacquire_samples = 0
        # Arc toward the last known edge. Brake while confirming a new reading
        # or when the last reading gave no clear direction for a search.
        left = right = 0.0
        if at_edge and not valid:
            self._set_curve_slew(1.0)
            if last * self.kp_line < 0:
                right = -self.SEARCH_WHEEL_RAD_S
            else:
                left = -self.SEARCH_WHEEL_RAD_S
        self.left_data.velocity_setpoint = left
        self.right_data.velocity_setpoint = right

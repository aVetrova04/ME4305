from math import isfinite, pi, sin
from time import ticks_ms, ticks_diff

from taskline import line_settings


class TaskIMU:
    """One automatic lane change; TaskLine steers on visible lines."""

    IDLE = 0
    FOLLOW_START = 1
    DEPART = 2
    TURN_BACK = 3
    FOLLOW_TARGET = 4
    DONE = 5
    STATE_NAMES = ("idle", "follow_start", "depart", "turn_back",
                   "follow_target", "done")

    # Starting values for tuning on the printed track.
    WHEEL_RADIUS_M = 0.035
    LANE_DIRECTION = 1               # +1 is left, -1 is right
    DEPART_AFTER_MS = 800
    TURN_BACK_AT_M = 0.100           # Legacy mode without a heading target.
    MANEUVER_TIMEOUT_MS = 8500
    TARGET_TIMEOUT_MS = 15000
    YAW_RATE_RAD_S = 0.5
    YAW_KP = 2.0
    MAX_YAW_CORRECTION = 1.5
    GAP_SPEED_RAD_S = 7.0
    GAP_MAX_TRIM_RAD_S = 4.0
    GAP_INNER_MIN_RAD_S = 1.5
    GAP_SPEED_STEP = 0.75    # Changes per 20 ms IMU tick.
    GAP_TRIM_STEP = 0.65
    GAP_TRIM_BLEND = 0.55
    GAP_RATE_FEEDBACK_SCALE = 0.60
    GAP_YAW_FEEDFORWARD = 2.0  # Wheel trim (rad/s) per commanded yaw (rad/s).
    LANE_SPACING_M = 0.20
    APPROACH_GAIN_RAD_M = 6.2
    APPROACH_ANGLE_RAD = 8 * pi / 180
    MAX_GAP_ADVANCE_M = 0.68    # Stop before CP1 if the target tape never appears.
    TARGET_LOSS_GRACE_MS = 100
    WHITE_MAX_TOTAL_WEIGHT = 0.20
    WHITE_CONFIRM_SAMPLES = 3
    TARGET_MIN_TOTAL_WEIGHT = 0.50
    TARGET_REACQUIRE_MIN_M = 0.16   # target line is about 0.20 m away
    TARGET_CONFIRM_SAMPLES = 2
    BAR_BLACK_WEIGHT = 0.50
    BAR_MIN_BLACK_SENSORS = 6
    BAR_CONFIRM_SAMPLES = 1

    def __init__(self, imu, line_task, left_data, right_data, shared=None):
        self.imu = imu
        self.line_task = line_task
        self.left_data = left_data
        self.right_data = right_data
        self.shared = shared
        self.go = False
        self.state = self.IDLE
        self.running = False
        self.stop_reason = None
        self.error = None
        self.base_speed = 0.0
        self.kp_line = 0.0
        self.max_line_correction = 0.0
        self.start_ms = 0
        self.turn_start_ms = 0
        self.target_start_ms = 0
        self.previous_ms = 0
        self.heading_start = 0.0
        self.relative_heading_rad = 0.0
        self.y_estimate_m = 0.0
        self.white_count = 0
        self.target_count = 0
        self.bar_count = 0
        self.cleared_start_line = False

    def start(self, base_speed, kp_line, max_correction,
              lane_direction=None, gps_handoff=False, depart_distance_m=None,
              turn_angle_deg=0, yaw_rate_rad_s=None, yaw_kp=None):
        """Change lanes; let the course scheduler end line follow at the GPS gate."""
        if self.running or self.line_task.running:
            raise RuntimeError("A steering task is already running")
        base_speed, kp_line, max_correction = line_settings(
            base_speed, kp_line, max_correction
        )
        if lane_direction is None:
            lane_direction = self.LANE_DIRECTION
        if lane_direction not in (-1, 1):
            raise ValueError("Lane direction must be +1 or -1")
        rate = self.YAW_RATE_RAD_S if yaw_rate_rad_s is None else float(yaw_rate_rad_s)
        gain = self.YAW_KP if yaw_kp is None else float(yaw_kp)
        angle = float(turn_angle_deg)
        if not (0 < rate <= 2 and 0 < gain <= 5 and isfinite(angle) and 0 <= angle <= 50):
            raise ValueError("Invalid lane yaw settings")
        if gps_handoff and (self.shared is None or not self.shared.gps_valid):
            raise ValueError("Lane handoff requires a valid GPS position")
        if depart_distance_m is not None:
            depart_distance_m = float(depart_distance_m)
            if (not .05 <= depart_distance_m <= 1 or self.shared is None
                    or not self.shared.gps_valid):
                raise ValueError("Lane lead-in requires a valid GPS origin")
        if self.shared is not None:
            if not self.shared.begin_task("imu"):
                raise RuntimeError("Another behavior owns the wheel requests")
        self.go = False
        self.lane_direction = lane_direction
        self.gps_handoff = gps_handoff
        self.depart_distance_m = depart_distance_m
        self.start_x_m = self.shared.x_m if depart_distance_m is not None else 0
        self.yaw_rate_target = rate
        self.yaw_gain = gain
        self.turn_angle_rad = angle * pi / 180
        self.turn_back_at_m = self.TURN_BACK_AT_M
        if self.turn_angle_rad:
            # Begin unwinding where the approach heading first drops below
            # the departure heading. There is no step in the heading target.
            self.turn_back_at_m = max(
                0.0, self.LANE_SPACING_M - self.turn_angle_rad / self.APPROACH_GAIN_RAD_M
            )
        self.base_speed = base_speed
        self.kp_line = kp_line
        self.max_line_correction = max_correction
        self.start_ms = ticks_ms()
        self.stop_reason = None
        self.error = None
        self.target_start_ms = 0
        self.y_estimate_m = 0.0
        self.relative_heading_rad = 0.0
        self.white_count = 0
        self.target_count = 0
        self.bar_count = 0
        self.cleared_start_line = False
        # TaskIMU owns the behavior; its line-following phase is subordinate.
        try:
            self.line_task.start(
                base_speed, kp_line, max_correction, claim=False
            )
        except Exception:
            if self.shared is not None:
                self.shared.complete_task("imu")
            raise
        self.state = self.FOLLOW_START
        self.running = True

    def stop(self, reason="operator"):
        self.go = False
        if self.shared is not None:
            self.shared.complete_task("imu")
        if self.line_task.running:
            self.line_task.stop(reason)
        self.left_data.velocity_setpoint = 0.0
        self.right_data.velocity_setpoint = 0.0
        self.running = False
        self.state = self.DONE
        self.stop_reason = reason

    def _request_yaw_rate(self, desired_rate):
        # Match the heading convention in angle mode. The independently
        # configured gyro sign is only used by the legacy rate-only mode.
        measured = self.heading_rate if self.turn_angle_rad else self.imu.yaw_rate_rad_s()
        error = desired_rate - measured
        correction = self.yaw_gain * error
        speed = self.base_speed
        limit = self.MAX_YAW_CORRECTION
        if self.turn_angle_rad:
            goal_speed = min(speed, self.GAP_SPEED_RAD_S)
            step = self.GAP_SPEED_STEP
            speed = self.gap_speed + max(-step, min(step, goal_speed - self.gap_speed))
            self.gap_speed = speed
            limit = min(self.GAP_MAX_TRIM_RAD_S, max(0.0, speed - self.GAP_INNER_MIN_RAD_S))
            correction = (self.GAP_RATE_FEEDBACK_SCALE * correction
                          + self.GAP_YAW_FEEDFORWARD * desired_rate)
        limit = min(speed, limit)
        correction = max(-limit, min(limit, correction))
        if self.turn_angle_rad:
            step = self.GAP_TRIM_STEP
            change = self.GAP_TRIM_BLEND * (correction - self.gap_trim)
            correction = self.gap_trim + max(-step, min(step, change))
            correction = max(-limit, min(limit, correction))
            self.gap_trim = correction

        # Lab 6's negative wheel requests move this robot forward.
        self.left_data.velocity_setpoint = min(0.0,
                                               -speed + correction)
        self.right_data.velocity_setpoint = min(0.0,
                                                -speed - correction)

    def _steer_gap(self):
        if self.turn_angle_rad:
            aim = self.turn_angle_rad
            if self.state == self.TURN_BACK:
                # Keep a shallow crossing angle until the sensor sees tape.
                # A position estimate alone cannot tell us we are centered.
                span = self.LANE_SPACING_M - self.turn_back_at_m
                remaining = self.LANE_SPACING_M - self.lane_direction * self.y_estimate_m
                fraction = max(0.0, min(1.0, remaining / span))
                approach = min(self.APPROACH_ANGLE_RAD, aim * 0.5)
                aim = approach + (aim - approach) * fraction
            target = self.lane_direction * aim
            rate = 3 * (target - self.relative_heading_rad)
            rate = max(-self.yaw_rate_target, min(self.yaw_rate_target, rate))
        else:
            direction = self.lane_direction if self.state == self.DEPART else -self.lane_direction
            rate = direction * self.yaw_rate_target
        self._request_yaw_rate(rate)

    def _ready_to_depart(self, now):
        if self.depart_distance_m is None:
            return ticks_diff(now, self.start_ms) >= self.DEPART_AFTER_MS
        if not self.shared.gps_valid or ticks_diff(now, self.start_ms) > 8000:
            raise RuntimeError("Lane lead-in did not reach its distance")
        return self.shared.x_m - self.start_x_m >= self.depart_distance_m

    def _bar_seen(self):
        weights = self.line_task.sensor.weights
        return (len(weights) == 8 and
                sum(w >= self.BAR_BLACK_WEIGHT for w in weights)
                >= self.BAR_MIN_BLACK_SENSORS)

    def taskimu_gen_fcn(self):
        while True:
            if (not self.running and self.shared is not None and
                    self.shared.is_task_requested("imu")):
                self.go = True
                try:
                    args = self.shared.get_requested_args("imu") or {}
                    self.start(**args)
                except Exception as exc:
                    self.error = str(exc)
                    self.stop_reason = "error"
                    self.shared.last_task_error = ("imu", self.error)
                    self.shared.complete_task("imu")
                    self.go = False

            if self.running:
                try:
                    now = ticks_ms()

                    if self.state == self.FOLLOW_START:
                        # TaskLine owns the wheel requests while on the line.
                        if not self.line_task.running:
                            self.stop("start_line_lost")
                        elif self._ready_to_depart(now):
                            left = self.left_data.velocity_setpoint
                            right = self.right_data.velocity_setpoint
                            self.gap_speed = max(0.0, -(left + right) / 2)
                            self.gap_trim = (left - right) / 2
                            self.line_task.stop("handoff")
                            self.heading_start = self.imu.heading_rad()
                            self.relative_heading_rad = 0.0
                            self.heading_rate = 0.0
                            self.y_estimate_m = 0.0
                            self.previous_ms = now
                            self.turn_start_ms = now
                            if self.gps_handoff:
                                self.gap_start_x_m = self.shared.x_m
                            self.target_best_weight = 0.0
                            self.white_count = 0
                            self.target_count = 0
                            self.cleared_start_line = False
                            self.state = self.DEPART
                            self._steer_gap()

                    elif self.state == self.DEPART or self.state == self.TURN_BACK:
                        if ticks_diff(now, self.turn_start_ms) > self.MANEUVER_TIMEOUT_MS:
                            self.stop("target_timeout")
                        else:
                            # TaskLine is paused: this task owns the sensor and steering.
                            centroid = self.line_task.sensor.update()
                            weight = self.line_task.sensor.total_weight
                            if weight <= self.WHITE_MAX_TOTAL_WEIGHT:
                                self.white_count += 1
                            else:
                                self.white_count = 0
                            if self.white_count >= self.WHITE_CONFIRM_SAMPLES:
                                self.cleared_start_line = True

                            dt_ms = ticks_diff(now, self.previous_ms)
                            self.previous_ms = now
                            if dt_ms < 0 or dt_ms > 200:
                                self.stop("scheduler_delay")
                            else:
                                heading = self.imu.heading_rad()
                                relative = (
                                    (heading - self.heading_start + pi) % (2 * pi)
                                    - pi
                                )
                                if self.turn_angle_rad and dt_ms:
                                    delta = (relative - self.relative_heading_rad + pi) % (2 * pi) - pi
                                    self.heading_rate = .5 * (self.heading_rate + delta * 1000 / dt_ms)
                                self.relative_heading_rad = relative

                                # Encoder speeds are negative during physical forward travel.
                                forward_m_s = -self.WHEEL_RADIUS_M * (
                                    self.left_data.measured_speed_rad_s
                                    + self.right_data.measured_speed_rad_s
                                ) / 2
                                self.y_estimate_m += (
                                    forward_m_s * sin(self.relative_heading_rad)
                                    * (dt_ms / 1000.0)
                                )

                                if (self.state == self.DEPART and
                                        self.lane_direction * self.y_estimate_m
                                        >= self.turn_back_at_m):
                                    self.state = self.TURN_BACK

                                target_visible = (self.state == self.TURN_BACK and
                                                  self.cleared_start_line and centroid is not None)
                                if target_visible:
                                    self.target_best_weight = max(self.target_best_weight, weight)
                                if target_visible and weight >= self.TARGET_MIN_TOTAL_WEIGHT:
                                    self.target_count += 1
                                else:
                                    self.target_count = 0

                                if (self.state == self.TURN_BACK and
                                        self.target_count >= self.TARGET_CONFIRM_SAMPLES):
                                    target_speed = self.base_speed
                                    if self.turn_angle_rad:
                                        target_speed = min(target_speed, self.GAP_SPEED_RAD_S)
                                    self.line_task.start(
                                        target_speed, self.kp_line,
                                        self.max_line_correction, claim=False,
                                        loss_grace_ms=(self.TARGET_LOSS_GRACE_MS
                                                       if self.turn_angle_rad else 0)
                                    )
                                    if self.turn_angle_rad:
                                        # Keep the wheel requests through the scheduler
                                        # handoff; TaskLine blends from the current split.
                                        self.line_task.join_target(centroid)
                                    self.target_start_ms = now
                                    self.state = self.FOLLOW_TARGET
                                elif (self.gps_handoff and
                                      self.shared.x_m - self.gap_start_x_m >= self.MAX_GAP_ADVANCE_M):
                                    self.error = "target tape not acquired (lateral %.0f mm, peak tape %.2f)" % (
                                        self.lane_direction * self.y_estimate_m * 1000,
                                        self.target_best_weight)
                                    self.stop("target_not_acquired")
                                else:
                                    self._steer_gap()

                                # A white gap and lateral travel distinguish
                                # the stop bar from the starting line.
                                if (not self.gps_handoff and self.running and
                                        self.state in (self.TURN_BACK,
                                                       self.FOLLOW_TARGET) and
                                        self.cleared_start_line and
                                        self.lane_direction * self.y_estimate_m
                                        >= self.TARGET_REACQUIRE_MIN_M and
                                        self._bar_seen()):
                                    self.stop("stop_bar")

                    elif self.state == self.FOLLOW_TARGET:
                        # Allow two bad channels; stop on the first match.
                        if not self.gps_handoff and self._bar_seen():
                            self.bar_count += 1
                        else:
                            self.bar_count = 0
                        if not self.gps_handoff and self.bar_count >= self.BAR_CONFIRM_SAMPLES:
                            self.stop("stop_bar")
                        elif not self.line_task.running:
                            self.stop("target_line_lost")
                        elif (not self.gps_handoff and
                              ticks_diff(now, self.target_start_ms) > self.TARGET_TIMEOUT_MS):
                            self.stop("stop_bar_timeout")

                except Exception as exc:
                    self.error = str(exc)
                    self.stop("error")

            yield self.state

from array import array
from math import isfinite
from time import ticks_ms, ticks_diff


def line_settings(base_speed, kp_line, max_correction):
    settings = abs(float(base_speed)), float(kp_line), abs(float(max_correction))
    if not all(isfinite(value) for value in settings):
        raise ValueError("Line settings must be finite")
    return settings


class TaskLine:
    """Centroid steering with optional IMU yaw damping and data capture."""

    MAX_SAMPLES = 1500        # 20 ms task period gives about 30 seconds
    NO_LINE = 1000000.0      # sent as a blank field in the CSV output
    EDGE_MM = 8.0
    SEARCH_MS = 420
    CENTER_LOSS_MS = 120
    SEARCH_WHEEL_RAD_S = 1.35
    TIGHT_BEND_SPEED_RAD_S = 1.0

    def __init__(self, sensor, left_data, right_data, config, shared=None,
                 imu=None, yaw_damping=0.0):
        self.sensor = sensor
        self.left_data = left_data
        self.right_data = right_data
        self.config = config
        self.shared = shared
        self.imu = imu
        self.yaw_damping = yaw_damping
        self.go = False

        self.running = False
        self.base_speed = 0.0
        self.kp_line = 0.0
        self.max_correction = 0.0
        self.centroid_mm = None
        self.elapsed_ms = 0
        self.start_ms = 0
        self.error = None
        self.stop_reason = None

        # Only a requested data capture needs these large buffers.
        self.time_ms = None
        self.centroid_log = None
        self.capture_count = 0
        self.capture_active = False
        self.capture_ready = False
        self.capture_reason = ""

    def start(self, base_speed, kp_line, max_correction, capture=False,
              claim=True, smooth_follow=False):
        base_speed, kp_line, max_correction = line_settings(
            base_speed, kp_line, max_correction
        )
        if capture:
            # Allocate before starting the wheels, not in the timed task loop.
            self.time_ms = array('I', [0] * self.MAX_SAMPLES)
            self.centroid_log = array('f', [0] * self.MAX_SAMPLES)
        else:
            self.time_ms = None
            self.centroid_log = None
        if self.shared is not None and claim:
            if not self.shared.begin_task("line"):
                raise RuntimeError("Another behavior owns the wheel requests")
        self.go = False
        self.base_speed = base_speed
        self.kp_line = kp_line
        self.max_correction = max_correction
        self.error = None
        self.stop_reason = None
        self.centroid_mm = None
        self.elapsed_ms = 0
        self.capture_count = 0
        self.capture_active = capture
        self.capture_ready = False
        self.capture_reason = ""
        self.start_ms = ticks_ms()
        self.smooth_follow = smooth_follow
        if smooth_follow:
            self.filtered_centroid = None
            self.filtered_yaw_rate = 0.0
            self.previous_correction = 0.0
            self.last_seen_centroid = None
            self.loss_started_ms = None
            self.reacquire_samples = 0
            self.reacquisitions = 0
            self.edge_demand = 0.0
            self.normal_slew = getattr(self.left_data, "velocity_slew_rad_s2", 0.0)
            self.left_data.drive_in_request_direction = True
            self.right_data.drive_in_request_direction = True
            self.left_data.brake_at_zero = True
            self.right_data.brake_at_zero = True
        self.running = True

    def stop(self, reason="operator"):
        self.running = False
        self.stop_reason = reason
        self.go = False
        if self.shared is not None:
            self.shared.complete_task("line")
        self.left_data.velocity_setpoint = 0.0
        self.right_data.velocity_setpoint = 0.0
        if getattr(self, "smooth_follow", False):
            self.left_data.drive_in_request_direction = False
            self.right_data.drive_in_request_direction = False
            self.left_data.brake_at_zero = False
            self.right_data.brake_at_zero = False
            if self.normal_slew:
                self.left_data.velocity_slew_rad_s2 = self.normal_slew
                self.right_data.velocity_slew_rad_s2 = self.normal_slew
        if self.capture_active:
            self.capture_active = False
            self.capture_reason = reason
            self.capture_ready = True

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
        #optimal deadband
        deadband = 6.5
        error = max(0.0, error - deadband) + min(0.0, error + deadband)
        yaw_rate = self.imu.yaw_rate_rad_s() if self.imu is not None else 0.0
        if not isfinite(yaw_rate):
            raise ValueError("Invalid IMU yaw rate during line follow")
        self.filtered_yaw_rate += 0.35 * (yaw_rate - self.filtered_yaw_rate)
        projected_offset = self.filtered_centroid + 2.0 * centroid_change
        #optimal subtrahend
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

    def _follow_sample(self, centroid):
        now = ticks_ms()
        valid = centroid is not None
        if valid and self.loss_started_ms is None:
            self.last_seen_centroid = centroid
            self._smooth_requests(centroid)
            return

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
                self.reacquisitions += 1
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

    def taskline_gen_fcn(self):
        while True:
            if (not self.running and self.shared is not None and
                    self.shared.is_task_requested("line")):
                self.go = True
                try:
                    args = self.shared.get_requested_args("line") or {}
                    if "claim" in args:
                        raise ValueError("Line requests must claim wheel ownership")
                    self.start(**args)
                except Exception as exc:
                    self.error = str(exc)
                    self.shared.last_task_error = ("line", self.error)
                    self.shared.complete_task("line")
                    self.go = False

            if self.running:
                try:
                    centroid = self.sensor.update()
                    self.elapsed_ms = ticks_diff(ticks_ms(), self.start_ms)
                    self.centroid_mm = centroid

                    if self.capture_active:
                        index = self.capture_count
                        self.time_ms[index] = self.elapsed_ms
                        if centroid is None:
                            self.centroid_log[index] = self.NO_LINE
                        else:
                            self.centroid_log[index] = centroid
                        self.capture_count = index + 1

                    if self.smooth_follow:
                        self._follow_sample(centroid)
                    elif centroid is None:
                        self.error = "Line centroid undefined"
                        self.stop("line_lost")
                    else:
                        correction = -self.kp_line * centroid
                        if self.imu is not None and self.yaw_damping:
                            yaw_rate = self.imu.yaw_rate_rad_s()
                            if not isfinite(yaw_rate):
                                raise ValueError("Invalid IMU yaw rate during line follow")
                            correction -= self.yaw_damping * yaw_rate
                        correction = max(-self.max_correction,
                                         min(self.max_correction, correction))

                        # Negative wheel speed is forward.
                        left_request = -self.base_speed + correction
                        right_request = -self.base_speed - correction
                        self.left_data.velocity_setpoint = min(0.0, left_request)
                        self.right_data.velocity_setpoint = min(0.0, right_request)

                        if self.capture_active and self.capture_count >= self.MAX_SAMPLES:
                            self.stop("complete")

                except Exception as exc:
                    self.error = str(exc)
                    self.stop("error")

            yield self.running

from array import array
from math import isfinite
from time import ticks_ms, ticks_diff


def line_settings(base_speed, kp_line, max_correction):
    settings = abs(float(base_speed)), float(kp_line), abs(float(max_correction))
    if not all(isfinite(value) for value in settings):
        raise ValueError("Line settings must be finite")
    return settings


class TaskLine:
    """Tape steering with optional rate damping and data capture."""

    MAX_SAMPLES = 1500        # 20 ms task period gives about 30 seconds
    NO_LINE = 1000000.0      # sent as a blank field in the CSV output
    CENTROID_ALPHA = .45     # Light filter at the 20 ms line period.
    CENTER_BAND_MM = .5
    TURN_IN_MM = 4.0
    EXTRA_TURN_GAIN = 1.15       # Extra slope, relative to the selected Kp.
    RATE_ALPHA = .45
    D_TRIM_LIMIT = .85           # rad/s per wheel, independent of the P limit.
    CRUISE_BLEND = .25           # Smooth changes in common speed at 20 ms.
    LOSS_CRAWL_RAD_S = 4.0
    LOSS_HOLD_MS = 30           # Ignore one missing sample at the 20 ms period.
    TARGET_INNER_MIN_RAD_S = 1.5
    TARGET_TRIM_STEP = .55      # Per 20 ms line update.

    def __init__(self, sensor, left_data, right_data, config, shared=None):
        self.sensor = sensor
        self.left_data = left_data
        self.right_data = right_data
        self.config = config
        self.shared = shared
        self.go = False

        self.running = False
        self.base_speed = 0.0
        self.kp_line = 0.0
        self.kd_line = 0.0       # Gain on tape offset rate, measured in mm/s.
        self.max_correction = 0.0
        self.centroid_mm = None
        self.filtered_mm = None
        self.filtered_rate = 0.0
        self.cruise_rad_s = None
        self.target_trim = None
        self.last_steer_ms = 0
        self.loss_grace_ms = 0
        self.elapsed_ms = 0
        self.start_ms = 0
        self.error = None

        # Only a requested data capture needs these large buffers.
        self.time_ms = None
        self.centroid_log = None
        self.capture_count = 0
        self.capture_active = False
        self.capture_ready = False
        self.capture_reason = ""

    def start(self, base_speed, kp_line, max_correction, capture=False,
              claim=True, loss_grace_ms=0):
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
        self.centroid_mm = None
        self.filtered_mm = None
        self.filtered_rate = 0.0
        self.cruise_rad_s = None
        self.target_trim = None
        self.last_steer_ms = 0
        self.loss_grace_ms = loss_grace_ms
        self.elapsed_ms = 0
        self.capture_count = 0
        self.capture_active = capture
        self.capture_ready = False
        self.capture_reason = ""
        self.start_ms = ticks_ms()
        self.running = True

    def join_target(self, centroid):
        """Start the tape controller from the IMU task's last wheel requests."""
        left = self.left_data.velocity_setpoint
        right = self.right_data.velocity_setpoint
        self.cruise_rad_s = max(0.0, -(left + right) / 2)
        self.target_trim = (left - right) / 2
        self.centroid_mm = self.filtered_mm = centroid

    def stop(self, reason="operator"):
        self.running = False
        self.go = False
        self.filtered_mm = None
        self.filtered_rate = 0.0
        self.cruise_rad_s = None
        if self.shared is not None:
            self.shared.complete_task("line")
        self.left_data.velocity_setpoint = 0.0
        self.right_data.velocity_setpoint = 0.0
        if self.capture_active:
            self.capture_active = False
            self.capture_reason = reason
            self.capture_ready = True

    def _steer(self, centroid):
        filtered = self.filtered_mm
        if filtered is None:
            filtered = centroid
        else:
            step = self.CENTROID_ALPHA * (centroid - filtered)
            filtered += step
            dt_ms = self.elapsed_ms - self.last_steer_ms
            if self.kd_line and 0 < dt_ms <= 80:
                rate = 1000.0 * step / dt_ms
                self.filtered_rate += self.RATE_ALPHA * (rate - self.filtered_rate)
            else:
                self.filtered_rate = 0.0
        self.filtered_mm = filtered
        self.last_steer_ms = self.elapsed_ms

        offset = abs(filtered)
        bend = max(0.0, offset - self.TURN_IN_MM) if self.kp_line else 0.0
        # Keep cruise on small errors. Recover a larger offset with more trim
        # and less forward speed, which also preserves authority on tight arcs.
        target_speed = self.base_speed * max(.55, 1.0 - .10 * bend)
        speed = self.cruise_rad_s
        if speed is None:
            speed = target_speed
        else:
            speed += self.CRUISE_BLEND * (target_speed - speed)
        trim = abs(self.kp_line) * (max(0.0, offset - self.CENTER_BAND_MM)
                                    + self.EXTRA_TURN_GAIN * bend)
        if filtered < 0:
            trim = -trim
        # Ease off when the tape is returning to center. Never let a noisy
        # rate sample add to the P trim or command an opposite turn.
        if self.kp_line and self.kd_line:
            damping = self.kd_line * self.filtered_rate
            if trim * damping < 0:
                limit = min(self.D_TRIM_LIMIT, abs(trim))
                trim += min(limit, max(-limit, damping))
        cap = min(self.max_correction, speed)
        trim = min(cap, max(-cap, trim))
        if self.kp_line < 0:
            trim = -trim
        if self.target_trim is not None:
            step = self.TARGET_TRIM_STEP
            trim = self.target_trim + max(-step, min(step, trim - self.target_trim))
            cap = min(cap, max(0.0, speed - self.TARGET_INNER_MIN_RAD_S))
            trim = max(-cap, min(cap, trim))
            self.target_trim = trim
        self.cruise_rad_s = speed

        # Tape left is positive. Forward requests are negative, so adding
        # positive trim slows the left wheel and speeds up the right wheel.
        self.left_data.velocity_setpoint = -speed + trim
        self.right_data.velocity_setpoint = -speed - trim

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

                    if centroid is None:
                        if self.elapsed_ms - self.last_steer_ms >= self.loss_grace_ms:
                            self.error = "Line centroid undefined"
                            self.stop("line_lost")
                        elif self.elapsed_ms - self.last_steer_ms > self.LOSS_HOLD_MS:
                            # Hold the last steering split briefly at crawl
                            # speed. A sustained loss still stops both wheels.
                            left = self.left_data.velocity_setpoint
                            right = self.right_data.velocity_setpoint
                            peak = max(abs(left), abs(right))
                            if peak > self.LOSS_CRAWL_RAD_S:
                                scale = self.LOSS_CRAWL_RAD_S / peak
                                self.left_data.velocity_setpoint = left * scale
                                self.right_data.velocity_setpoint = right * scale
                            left = self.left_data.velocity_setpoint
                            right = self.right_data.velocity_setpoint
                            self.cruise_rad_s = -(left + right) / 2
                            if self.target_trim is not None:
                                self.target_trim = (left - right) / 2
                    else:
                        self._steer(centroid)

                        if self.capture_active and self.capture_count >= self.MAX_SAMPLES:
                            self.stop("complete")

                except Exception as exc:
                    self.error = str(exc)
                    self.stop("error")

            yield self.running

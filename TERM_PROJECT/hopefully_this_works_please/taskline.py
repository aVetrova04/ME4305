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
              claim=True):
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
        self.running = True

    def stop(self, reason="operator"):
        self.running = False
        self.stop_reason = reason
        self.go = False
        if self.shared is not None:
            self.shared.complete_task("line")
        self.left_data.velocity_setpoint = 0.0
        self.right_data.velocity_setpoint = 0.0
        if self.capture_active:
            self.capture_active = False
            self.capture_reason = reason
            self.capture_ready = True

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

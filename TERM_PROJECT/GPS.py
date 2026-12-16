"""Track pose from the cumulative wheel counts and IMU heading."""

import math

GPS_PERIOD_MS = 20


class GPS:
    DEFAULT_WHEEL_RADIUS_M = 0.035
    DEFAULT_FORWARD_SIGN = -1

    def __init__(self, imu, left_encoder, right_encoder, shared,
                 wheel_radius_m=DEFAULT_WHEEL_RADIUS_M,
                 ticks_per_wheel_revolution=1440,
                 forward_sign=DEFAULT_FORWARD_SIGN):
        if wheel_radius_m <= 0:
            raise ValueError("Wheel radius must be positive")
        if ticks_per_wheel_revolution <= 0:
            raise ValueError("Encoder ticks per revolution must be positive")
        if forward_sign not in (-1, 1):
            raise ValueError("forward_sign must be -1 or 1")

        self.imu = imu
        self.left_encoder = left_encoder
        self.right_encoder = right_encoder
        self.shared = shared
        self.wheel_radius_m = float(wheel_radius_m)
        self.ticks_per_wheel_revolution = int(ticks_per_wheel_revolution)
        self.forward_sign = forward_sign
        self.metres_per_tick = (
            2.0 * math.pi * self.wheel_radius_m /
            self.ticks_per_wheel_revolution
        )

        self.enabled = True
        self._rebaseline = False
        self.x_m = 0.0
        self.y_m = 0.0
        self.origin_heading_rad = 0.0
        self.previous_heading_rad = 0.0
        self.previous_left_ticks = 0
        self.previous_right_ticks = 0
        self.reset_origin()

    @staticmethod
    def _wrap_pi(angle):
        return (angle + math.pi) % (2.0 * math.pi) - math.pi

    @staticmethod
    def _encoder_position(encoder):
        # Use the cumulative count across diagnostic encoder resets.
        getter = getattr(encoder, "get_total_position", None)
        if getter is not None:
            return getter()
        return encoder.get_position()

    def reset_origin(self):
        """Set the current pose as launch origin."""
        heading = float(self.imu.heading_rad())
        if not math.isfinite(heading):
            raise ValueError("Invalid IMU heading at GPS origin")

        self.origin_heading_rad = heading
        self.previous_heading_rad = 0.0
        self.previous_left_ticks = self._encoder_position(self.left_encoder)
        self.previous_right_ticks = self._encoder_position(self.right_encoder)
        self.x_m = 0.0
        self.y_m = 0.0
        self.shared.cancel_all_tasks()
        self._rebaseline = False
        self.shared.update_position(0.0, 0.0, 0.0, heading)

    def update(self):
        """Integrate one encoder/heading sample."""
        imu_heading = float(self.imu.heading_rad())
        if not math.isfinite(imu_heading):
            raise ValueError("IMU returned a non-finite heading")

        left_ticks = self._encoder_position(self.left_encoder)
        right_ticks = self._encoder_position(self.right_encoder)
        relative_heading = self._wrap_pi(
            imu_heading - self.origin_heading_rad
        )

        if self._rebaseline:
            # Drop an uncertain interval after a sensor-read exception.
            self.previous_left_ticks = left_ticks
            self.previous_right_ticks = right_ticks
            self.previous_heading_rad = relative_heading
            self._rebaseline = False
            self.shared.update_position(
                self.x_m, self.y_m, relative_heading, imu_heading
            )
            return self.x_m, self.y_m

        delta_left = left_ticks - self.previous_left_ticks
        delta_right = right_ticks - self.previous_right_ticks
        self.previous_left_ticks = left_ticks
        self.previous_right_ticks = right_ticks

        centre_ticks = 0.5 * (delta_left + delta_right)
        distance_m = self.forward_sign * centre_ticks * self.metres_per_tick
        heading_change = self._wrap_pi(
            relative_heading - self.previous_heading_rad
        )
        midpoint_heading = self._wrap_pi(
            self.previous_heading_rad + 0.5 * heading_change
        )
        self.x_m += distance_m * math.cos(midpoint_heading)
        self.y_m += distance_m * math.sin(midpoint_heading)
        self.previous_heading_rad = relative_heading

        self.shared.update_position(
            self.x_m, self.y_m, relative_heading, imu_heading
        )
        return self.x_m, self.y_m

    def get_coordinates(self):
        return self.x_m, self.y_m

    def stop(self):
        self.enabled = False

    def start(self):
        self.reset_origin()
        self.enabled = True

    def taskgps_gen_fcn(self):
        """cotask-compatible generator; always yields to other tasks."""
        while True:
            if self.enabled:
                try:
                    self.update()
                except Exception as exc:
                    self.shared.gps_valid = False
                    self.shared.gps_error = str(exc)
                    self._rebaseline = True
            yield self.shared.gps_valid

"""
The launch is (0, 0).

Waypoint forms (distances in metres):
    (x_m, y_m, trigger_radius_m, task_name)
    (x_m, y_m, trigger_radius_m, task_name, max_triggers)
    (x_m, y_m, trigger_radius_m, task_name, max_triggers, task_args)

Romi must leave and re-enter the radius for another trigger to count.
"""

import math

from share import SharedData

GPS_PERIOD_MS = 20


class GPS:
    DEFAULT_WHEEL_RADIUS_M = 0.035
    DEFAULT_FORWARD_SIGN = -1

    def __init__(self, imu, left_encoder, right_encoder, shared,
                 waypoints=(), wheel_radius_m=DEFAULT_WHEEL_RADIUS_M,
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
        self.shared = shared if shared is not None else SharedData()
        self.wheel_radius_m = float(wheel_radius_m)
        self.ticks_per_wheel_revolution = int(ticks_per_wheel_revolution)
        self.forward_sign = forward_sign
        self.metres_per_tick = (
            2.0 * math.pi * self.wheel_radius_m /
            self.ticks_per_wheel_revolution
        )

        self.waypoints = self._validate_waypoints(waypoints)
        self.trigger_counts = [0] * len(self.waypoints)
        self.pending_triggers = [0] * len(self.waypoints)
        self._waypoint_inside = [False] * len(self.waypoints)
        self._inflight_waypoint_index = None
        self._last_started_request_id = 0
        self._last_cancelled_request_id = 0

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
        # The monotonic count survives EncoderDriver.zero(), which is used by
        # the motor-diagnostic task to reset its separate logical position.
        getter = getattr(encoder, "get_total_position", None)
        if getter is not None:
            return getter()
        return encoder.get_position()

    @staticmethod
    def _validate_waypoints(waypoints):
        validated = []
        for index, waypoint in enumerate(waypoints):
            if len(waypoint) not in (4, 5, 6):
                raise ValueError(
                    "Waypoint %d must have 4, 5, or 6 fields" % index
                )

            x_m = float(waypoint[0])
            y_m = float(waypoint[1])
            radius_m = float(waypoint[2])
            task_name = waypoint[3]
            raw_trigger_limit = waypoint[4] if len(waypoint) >= 5 else 1
            max_triggers = int(raw_trigger_limit)
            if max_triggers != raw_trigger_limit:
                raise ValueError("Waypoint max_triggers must be a whole number")
            task_args = waypoint[5] if len(waypoint) == 6 else {}

            if not (math.isfinite(x_m) and math.isfinite(y_m) and
                    math.isfinite(radius_m)):
                raise ValueError("Waypoint coordinates/radius must be finite")
            if radius_m <= 0:
                raise ValueError("Waypoint trigger radius must be positive")
            if max_triggers < 0:
                raise ValueError("Waypoint max_triggers cannot be negative")
            if task_name not in SharedData.TASK_NAMES:
                raise ValueError("Unknown waypoint task: " + str(task_name))
            if task_args is None:
                task_args = {}
            if not isinstance(task_args, dict):
                raise TypeError("Waypoint task_args must be a dictionary")

            validated.append((x_m, y_m, radius_m, task_name,
                              max_triggers, dict(task_args)))
        return tuple(validated)

    def reset_origin(self):
        """Set the current pose as launch origin and reset trigger accounting."""
        heading = float(self.imu.heading_rad())
        if not math.isfinite(heading):
            raise ValueError("Invalid IMU heading at GPS origin")

        self.origin_heading_rad = heading
        self.previous_heading_rad = 0.0
        self.previous_left_ticks = self._encoder_position(self.left_encoder)
        self.previous_right_ticks = self._encoder_position(self.right_encoder)
        self.x_m = 0.0
        self.y_m = 0.0
        self.trigger_counts = [0] * len(self.waypoints)
        self.pending_triggers = [0] * len(self.waypoints)
        self._waypoint_inside = [False] * len(self.waypoints)
        self._inflight_waypoint_index = None
        self.shared.cancel_all_tasks()
        self._last_started_request_id = self.shared.last_started_request_id
        self._last_cancelled_request_id = self.shared.last_cancelled_request_id
        self._rebaseline = False
        self.shared.update_position(0.0, 0.0, 0.0, heading)

    def update(self):
        """Integrate one encoder/heading sample and evaluate all waypoints."""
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
        self._check_waypoints()
        return self.x_m, self.y_m

    def _sync_task_acknowledgements(self):
        # A waypoint count advances when a task actually claims its request.
        # This distinguishes a task execution from a request that remains
        # pending for a Dictator or is cancelled because its arguments are bad.
        started_id = self.shared.last_started_request_id
        if started_id != self._last_started_request_id:
            started_index = self.shared.last_started_waypoint
            if 0 <= started_index < len(self.trigger_counts):
                self.trigger_counts[started_index] += 1
            if self._inflight_waypoint_index == started_index:
                self._inflight_waypoint_index = None
            self._last_started_request_id = started_id

        cancelled_id = self.shared.last_cancelled_request_id
        if cancelled_id != self._last_cancelled_request_id:
            cancelled_index = self.shared.last_cancelled_waypoint
            if self._inflight_waypoint_index == cancelled_index:
                self._inflight_waypoint_index = None
            self._last_cancelled_request_id = cancelled_id

    def _check_waypoints(self):
        self._sync_task_acknowledgements()

        # Record every outside->inside transition.  Pending entries are queued
        # while another behavior owns the wheels; repeated entries are not lost.
        for index, waypoint in enumerate(self.waypoints):
            x_m, y_m, radius_m = waypoint[0], waypoint[1], waypoint[2]
            max_triggers = waypoint[4]
            dx = self.x_m - x_m
            dy = self.y_m - y_m
            inside_now = (dx * dx + dy * dy) <= radius_m * radius_m

            inflight = (1 if self._inflight_waypoint_index == index else 0)
            if (inside_now and not self._waypoint_inside[index] and
                    self.trigger_counts[index] +
                    self.pending_triggers[index] + inflight < max_triggers):
                self.pending_triggers[index] += 1
            self._waypoint_inside[index] = inside_now

        # Issue at most one request per GPS sample.  A count is acknowledged
        # later, when the behavior calls begin_task() and actually starts.
        for index, waypoint in enumerate(self.waypoints):
            if self.pending_triggers[index] <= 0:
                continue
            task_name = waypoint[3]
            task_args = waypoint[5]
            if self.shared.request_task(
                    task_name, waypoint_index=index, task_args=task_args):
                self.pending_triggers[index] -= 1
                self._inflight_waypoint_index = index
                break

    def get_coordinates(self):
        return self.x_m, self.y_m

    def get_status(self):
        return {
            "x_m": self.x_m,
            "y_m": self.y_m,
            "heading_rad": self.shared.heading_rad,
            "trigger_counts": tuple(self.trigger_counts),
            "pending_triggers": tuple(self.pending_triggers),
            "inflight_waypoint": self._inflight_waypoint_index,
        }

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

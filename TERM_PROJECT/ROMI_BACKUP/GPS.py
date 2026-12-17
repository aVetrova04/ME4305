"""Encoder/IMU dead reckoning and cooperative dispatch in map coordinates.

Routes are ordered rows (x_mm, y_mm, behavior, kwargs). Each row's location
is the gate for starting its behavior. "line" takes an until_mm coordinate,
"straight" accepts an absolute target_map_mm, and "turn" keeps its angle
interface. A "wall" row waits for a physical bumper press at rest.
An optional line_loss_fallback_speed_rad_s on a "line" row allows a slow
straight handoff to until_mm when the tape centroid disappears.
Wheel control remains in the tasks. GPS only requests, monitors and stops them.
"""

import math
from time import ticks_diff, ticks_ms

GPS_PERIOD_MS = 20
MAP_ORIGIN_MM = (100, 800)


class GPS:
    DEFAULT_WHEEL_RADIUS_M = 0.035
    DEFAULT_FORWARD_SIGN = -1
    REQUEST_TIMEOUT_MS = 1000
    WALL_STOP_MS = 120
    WALL_BACKUP_MM = 100
    WALL_BACKUP_ERROR_MM = 5
    WALL_TURN_DEG = 90  # Internal CCW-positive convention. Operator display: -90 CW-positive.
    LINE_APPROACH_MM = 180.0
    LINE_APPROACH_SPEED_RAD_S = 1.1
    LINE_SETTLE_SPEED_RAD_S = 0.45
    LINE_SETTLE_DRIFT_M = 0.0005
    LINE_SETTLE_MS = 180
    LINE_SETTLE_TIMEOUT_MS = 1200
    LINE_MAX_HEADING_SWEEP_RAD = math.radians(210.0)
    LINE_HEADING_CHANGE_RAD = math.radians(0.5)
    LINE_WHEEL_TURN_WITHOUT_HEADING_RAD = math.radians(15.0)
    LINE_PROGRESS_MM = 12.0
    LINE_PROGRESS_TIMEOUT_MS = 5000
    DIAGNOSTIC_TRACK_M = 0.140

    def __init__(self, imu, left_encoder, right_encoder, shared,
                 waypoints=(), wheel_radius_m=DEFAULT_WHEEL_RADIUS_M,
                 ticks_per_wheel_revolution=1440,
                 forward_sign=DEFAULT_FORWARD_SIGN, origin_mm=MAP_ORIGIN_MM,
                 map_y_sign=1, gate_radius_mm=15, timeout_ms=25_000,
                 recover_on_bumper=True, initial_heading_rad=0.0,
                 sample_line_yaw=False):
        if wheel_radius_m <= 0 or ticks_per_wheel_revolution <= 0:
            raise ValueError("Wheel radius and ticks per revolution must be positive")
        if forward_sign not in (-1, 1) or map_y_sign not in (-1, 1):
            raise ValueError("Encoder and map Y signs must be -1 or 1")
        if gate_radius_mm <= 0 or timeout_ms <= 0:
            raise ValueError("GPS gate radius and timeout must be positive")

        self.imu = imu
        self.sample_line_yaw = sample_line_yaw
        self._heading_and_yaw = getattr(imu, "heading_and_yaw_rate_rad", None)
        self._cached_yaw_rate_rad_s = 0.0
        self.left_encoder = left_encoder
        self.right_encoder = right_encoder
        self.shared = shared
        self.wheel_radius_m = wheel_radius_m
        self.ticks_per_wheel_revolution = ticks_per_wheel_revolution
        self.forward_sign = forward_sign
        self.map_y_sign = map_y_sign
        self.origin_mm = origin_mm
        if not math.isfinite(initial_heading_rad):
            raise ValueError("Initial map heading must be finite")
        self.initial_heading_rad = self._wrap_pi(initial_heading_rad)
        self.metres_per_tick = 2.0 * math.pi * wheel_radius_m / ticks_per_wheel_revolution
        self.gate_radius_mm = gate_radius_mm
        self.timeout_ms = timeout_ms
        self.recover_on_bumper = recover_on_bumper
        self.waypoints = tuple(waypoints)
        for _, _, action, args in self.waypoints:
            if action not in shared.TASK_NAMES and action != "wall":
                raise ValueError("Unknown GPS behavior: " + action)
            if action == "line" and "until_mm" not in args:
                raise ValueError("A line waypoint requires until_mm")

        self.x_m = origin_mm[0] / 1000.0
        self.y_m = origin_mm[1] / 1000.0
        self.tasks = {}
        self.running = False
        self.completed = False
        self.line_fallback_used = False
        self.error = None
        self.events = []
        self.index = 0
        self.action = None
        self.recovery = None

    @staticmethod
    def _wrap_pi(angle):
        return (angle + math.pi) % (2 * math.pi) - math.pi

    @staticmethod
    def _encoder_position(encoder):
        getter = getattr(encoder, "get_total_position", None)
        return getter() if getter is not None else encoder.get_position()

    def _read_heading(self):
        if self.sample_line_yaw:
            if self._heading_and_yaw is None:
                heading, yaw = self.imu.heading_rad(), self.imu.yaw_rate_rad_s()
            else:
                heading, yaw = self._heading_and_yaw()
            if not math.isfinite(yaw):
                raise ValueError("Invalid IMU yaw rate")
            self._cached_yaw_rate_rad_s = yaw
        else:
            heading = float(self.imu.heading_rad())
        if not math.isfinite(heading):
            raise ValueError("Invalid IMU heading")
        return heading

    def yaw_rate_rad_s(self):
        """Reuse the IMU sample taken during the last position update."""
        return self._cached_yaw_rate_rad_s

    def start(self, tasks):
        if self.running:
            raise RuntimeError("GPS is already running")
        if self.shared.wall_pressed:
            raise RuntimeError("Release the bumper before starting")
        self.tasks = tasks
        imu_heading = self._read_heading()
        self.origin_heading_rad = imu_heading - self.initial_heading_rad
        self.previous_heading_rad = self.initial_heading_rad
        self.previous_left_ticks = self._encoder_position(self.left_encoder)
        self.previous_right_ticks = self._encoder_position(self.right_encoder)
        self.x_m = self.origin_mm[0] / 1000.0
        self.y_m = self.origin_mm[1] / 1000.0
        self.shared.update_position(self.x_m, self.y_m, self.initial_heading_rad, imu_heading)
        self.shared.clear_wall_flag()
        self.index = 0
        self.action = None
        self.recovery = None
        self.completed = False
        self.line_fallback_used = False
        self.error = None
        self.events = []
        self.phase_ms = ticks_ms()
        self.running = True

    def _update_position(self):
        imu_heading = self._read_heading()
        heading = self._wrap_pi(imu_heading - self.origin_heading_rad)
        left = self._encoder_position(self.left_encoder)
        right = self._encoder_position(self.right_encoder)
        if self.action != "turn":
            left_delta = left - self.previous_left_ticks
            right_delta = right - self.previous_right_ticks
            centre_ticks = 0.5 * (left_delta + right_delta)
            distance = self.forward_sign * centre_ticks * self.metres_per_tick
            heading_delta = self._wrap_pi(heading - self.previous_heading_rad)
            midpoint = self.previous_heading_rad + 0.5 * heading_delta
            self.x_m += distance * math.cos(midpoint)
            self.y_m += self.map_y_sign * distance * math.sin(midpoint)
            if self.action == "imu" and self.line_stop_radius_mm is not None:
                self.line_travel_m += abs(distance)
                self.line_imu_yaw_rad += heading_delta
                wheel_delta = (self.forward_sign * (right_delta - left_delta) *
                               self.metres_per_tick / self.DIAGNOSTIC_TRACK_M)
                wheel_midpoint = self.line_start_heading_rad + self.line_wheel_yaw_rad + 0.5 * wheel_delta
                self.line_wheel_y_m += self.map_y_sign * distance * math.sin(wheel_midpoint)
                self.line_wheel_yaw_rad += wheel_delta
                if abs(self.line_imu_yaw_rad - self.line_heading_reference) >= self.LINE_HEADING_CHANGE_RAD:
                    self.line_heading_reference = self.line_imu_yaw_rad
                    self.line_wheel_heading_reference = self.line_wheel_yaw_rad

        # Consume encoder samples during turns so the next move starts fresh.
        self.previous_left_ticks = left
        self.previous_right_ticks = right
        self.previous_heading_rad = heading
        self.shared.update_position(self.x_m, self.y_m, heading, imu_heading)

    def get_coordinates(self):
        """Return the absolute map position in metres."""
        return self.x_m, self.y_m

    def _near(self, point_mm):
        dx = self.x_m * 1000 - point_mm[0]
        dy = self.y_m * 1000 - point_mm[1]
        return dx * dx + dy * dy <= self.gate_radius_mm ** 2

    def _record(self, event, action):
        self.events.append((event, action, self.x_m * 1000, self.y_m * 1000))

    def _request(self, name, args, now):
        args = dict(args)
        self.until_mm = args.pop("until_mm", None)
        self.line_fallback_speed = args.pop("line_loss_fallback_speed_rad_s", None)
        self.line_stop_radius_mm = args.pop("settled_radius_mm", None)
        if self.line_stop_radius_mm is not None:
            if (name != "imu" or self.until_mm is None or
                    not math.isfinite(self.line_stop_radius_mm) or self.line_stop_radius_mm <= 0):
                raise ValueError("A settled IMU endpoint requires a positive GPS radius")
            self.line_target_dx = self.until_mm[0] - self.x_m * 1000
            self.line_target_dy = self.until_mm[1] - self.y_m * 1000
            target_distance = math.sqrt(self.line_target_dx ** 2 + self.line_target_dy ** 2)
            if target_distance > 0:
                self.line_target_dx /= target_distance
                self.line_target_dy /= target_distance
            self.line_progress_mark_mm = target_distance
            self.line_progress_ms = now
            self.line_brake_ms = None
            self.line_still_ms = None
            self.line_travel_m = 0.0
            self.line_imu_yaw_rad = 0.0
            self.line_wheel_yaw_rad = 0.0
            self.line_heading_reference = 0.0
            self.line_wheel_heading_reference = 0.0
            self.line_start_heading_rad = self.shared.heading_rad
            self.line_wheel_y_m = self.y_m
        if name == "imu" and self.until_mm is not None:
            args["gps_handoff"] = True
        if not self.shared.request_task(name, self.index, args):
            raise RuntimeError("Could not request " + name)
        self.action = name
        self.request_id = self.shared.requested_request_id
        self.request_started = False
        self.phase_ms = now

    def _motion_done(self, now):
        name = self.action
        task = self.tasks[name]
        elapsed = ticks_diff(now, self.phase_ms)
        if not self.request_started:
            if self.shared.requested_request_id == self.request_id:
                if elapsed >= self.REQUEST_TIMEOUT_MS:
                    raise RuntimeError(name + " did not claim the GPS request")
                return False
            if self.shared.last_started_request_id != self.request_id:
                raise RuntimeError("%s failed to start (%s)" % (name, task.error))
            self.request_started = True
            self._record("start", name)

        if self.line_stop_radius_mm is not None and (task.running or self.line_brake_ms is not None):
            return self._settled_line_endpoint(task, now, elapsed)

        if task.running:
            if (self.until_mm is not None and self._near(self.until_mm) and
                    (name != "imu" or task.state == task.FOLLOW_TARGET)):
                task.stop("gps_handoff")
                self._record("complete", name)
                return True
            if elapsed >= self.timeout_ms:
                raise RuntimeError(name + " timed out")
            return False

        if (name == "line" and task.stop_reason == "line_lost" and
                self.line_fallback_speed is not None):
            self.line_fallback_used = True
            self._record("line_lost", name)
            if self._near(self.until_mm):
                return True
            self._request("straight", {
                "target_map_mm": self.until_mm,
                "allowable_error_mm": self.gate_radius_mm,
                "max_forward_speed_rad_s": self.line_fallback_speed,
            }, now)
            return False

        if name in ("straight", "turn"):
            success = task.completed and task.stop_reason == "complete"
        elif name == "imu":
            success = self.until_mm is None and task.stop_reason in ("target_acquired", "stop_bar")
        else:
            success = False
        if not success:
            raise RuntimeError("%s ended early (%s)" %
                               (name, task.error or getattr(task, "stop_reason", None)))
        self._record("complete", name)
        return True

    def _settled_line_endpoint(self, task, now, elapsed):
        dx = self.until_mm[0] - self.x_m * 1000
        dy = self.until_mm[1] - self.y_m * 1000
        error = math.sqrt(dx * dx + dy * dy)
        radius = self.line_stop_radius_mm
        if abs(self.line_wheel_yaw_rad - self.line_wheel_heading_reference) >= self.LINE_WHEEL_TURN_WITHOUT_HEADING_RAD:
            raise RuntimeError("IMU heading stayed flat while the wheel encoders indicated a turn")
        if self.line_brake_ms is None:
            if abs(self.line_imu_yaw_rad) > self.LINE_MAX_HEADING_SWEEP_RAD:
                raise RuntimeError("Line follow looped away from its launch heading")
            if elapsed >= self.timeout_ms:
                raise RuntimeError("IMU line follow timed out")
            remaining = dx * self.line_target_dx + dy * self.line_target_dy
            passed = remaining <= 0.0
            on_tape = getattr(task.line_task, "loss_started_ms", None) is None
            if on_tape and (error <= 0.75 * radius or (passed and error <= radius)):
                task.stop("gps_handoff", brake=True)
                self.line_brake_ms = now
            elif passed:
                if error <= radius:
                    raise RuntimeError("Tape not confirmed at the GPS endpoint")
                raise RuntimeError("Passed line target %.1f mm away (limit %.1f mm)" % (error, radius))
            else:
                if self.line_progress_mark_mm - remaining >= self.LINE_PROGRESS_MM:
                    self.line_progress_mark_mm = remaining
                    self.line_progress_ms = now
                elif ticks_diff(now, self.line_progress_ms) >= self.LINE_PROGRESS_TIMEOUT_MS:
                    raise RuntimeError("IMU line follow made less than %.0f mm progress in %d s" %
                                       (self.LINE_PROGRESS_MM, self.LINE_PROGRESS_TIMEOUT_MS // 1000))
                if error < self.LINE_APPROACH_MM:
                    speed = self.LINE_APPROACH_SPEED_RAD_S
                    speed += (task.base_speed - speed) * error / self.LINE_APPROACH_MM
                    task.limit_line_speed(speed)
            return False

        speed = max(abs(task.left_data.measured_speed_rad_s),
                    abs(task.right_data.measured_speed_rad_s))
        if speed > self.LINE_SETTLE_SPEED_RAD_S:
            self.line_still_ms = None
        elif (self.line_still_ms is None or
              abs(self.x_m - self.line_still_x) + abs(self.y_m - self.line_still_y) > self.LINE_SETTLE_DRIFT_M):
            self.line_still_ms = now
            self.line_still_x, self.line_still_y = self.x_m, self.y_m
        elif ticks_diff(now, self.line_still_ms) >= self.LINE_SETTLE_MS:
            if error > radius:
                raise RuntimeError("Settled line endpoint %.1f mm away (limit %.1f mm)" % (error, radius))
            task.stop("gps_handoff")
            self._record("complete", "imu")
            return True
        if ticks_diff(now, self.line_brake_ms) >= self.LINE_SETTLE_TIMEOUT_MS:
            raise RuntimeError("Wheels did not settle at the line endpoint")
        return False

    def _advance(self, now):
        self.index += 1
        self.action = None
        self.phase_ms = now

    def _begin_recovery(self, now):
        self.expected_wall = self.action == "wall"
        self._record("contact", "wall")
        if self.action in self.tasks:
            self.tasks[self.action].stop("wall_contact")
        self.action = None
        self.recovery = "brake"
        self.phase_ms = now
        self.shared.clear_wall_flag()

    def _service_recovery(self, now):
        if self.shared.wall:
            raise RuntimeError("Bumper pressed again during wall recovery")
        if self.recovery == "brake":
            if ticks_diff(now, self.phase_ms) >= self.WALL_STOP_MS:
                heading = self.shared.heading_rad
                target_mm = (
                    self.x_m * 1000 - self.WALL_BACKUP_MM * math.cos(heading),
                    self.y_m * 1000 - self.WALL_BACKUP_MM * self.map_y_sign * math.sin(heading),
                )
                self._request("straight", {
                    "target_map_mm": target_mm,
                    "allowable_error_mm": self.WALL_BACKUP_ERROR_MM,
                    "backwards": True,
                }, now)
                self.recovery = "backup"
        elif self._motion_done(now):
            if self.recovery == "backup":
                if self.shared.wall_pressed:
                    raise RuntimeError("Bumper still pressed after backup. Turn cancelled")
                self._request("turn", {"desired_angle_deg": self.WALL_TURN_DEG}, now)
                self.recovery = "turn"
            else:
                self.recovery = None
                if self.shared.wall_pressed:
                    raise RuntimeError("Bumper is still pressed after recovery")
                self._record("complete", "wall")
                if not self.expected_wall:
                    raise RuntimeError("Unexpected bumper contact; recovery completed")
                self._advance(now)

    def update(self):
        """Run one positioning/dispatch pass and return to the scheduler."""
        if not self.running:
            return
        try:
            self._update_position()
        except Exception as exc:
            self.shared.gps_valid = False
            self.shared.gps_error = str(exc)
            self.error = self.shared.gps_error
            self.stop("gps_error")
            return
        try:
            now = ticks_ms()
            if self.recovery is not None:
                self._service_recovery(now)
            elif self.shared.wall:
                if not self.recover_on_bumper:
                    raise RuntimeError("PC12 bumper pressed during GPS test")
                self._begin_recovery(now)
            elif self.action == "wall":
                if ticks_diff(now, self.phase_ms) >= self.timeout_ms:
                    raise RuntimeError("Timed out waiting for bumper press")
            elif self.action is not None:
                if self._motion_done(now):
                    self._advance(now)
            elif self.index == len(self.waypoints):
                self.completed = True
                self.running = False
            else:
                x_mm, y_mm, action, args = self.waypoints[self.index]
                if self._near((x_mm, y_mm)):
                    if action == "wall":
                        self.action = action
                        self.phase_ms = now
                        self._record("start", action)
                    else:
                        self._request(action, args, now)
                elif ticks_diff(now, self.phase_ms) >= self.timeout_ms:
                    raise RuntimeError("Did not reach GPS waypoint %d (%s, %s mm)" %
                                       (self.index + 1, x_mm, y_mm))
        except Exception as exc:
            self.error = str(exc)
            self.stop("gps_error")

    def stop(self, reason="operator"):
        if self.action in self.tasks:
            self.tasks[self.action].stop(reason)
        self.shared.cancel_all_tasks()
        self.running = False
        self.action = None
        self.recovery = None

    def taskgps_gen_fcn(self):
        while True:
            self.update()
            yield self.running

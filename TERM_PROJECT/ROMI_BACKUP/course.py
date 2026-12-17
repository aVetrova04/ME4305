"""Run the ordered checkpoint sequence using GPS and the existing behavior tasks."""
from math import cos, isfinite, sin
from time import ticks_diff, ticks_ms

from taskline import line_settings


class Course:
    def __init__(self, checkpoints, shared, tasks, radius_mm, straight_error_mm,
                 handoff_timeout_ms, wall_distance_mm, wall_speed_rad_s,
                 map_y_sign=1):
        self.checkpoints = checkpoints
        self.shared = shared
        self.tasks = tasks
        self.radius_mm = radius_mm
        self.straight_error_mm = straight_error_mm
        self.handoff_timeout_ms = handoff_timeout_ms
        self.wall_distance_mm = wall_distance_mm
        self.wall_speed_rad_s = wall_speed_rad_s
        self.map_y_sign = map_y_sign
        self.running = False
        self.active = None

    def start(self, bumper_configured):
        missing = []
        for label, _, actions in self.checkpoints:
            for kind, args in actions:
                if kind in ("line", "imu"):
                    keys = ("base_speed", "kp_line", "max_correction")
                    if any(args.get(key) is None for key in keys):
                        missing.append(label + " line settings")
                    elif min(line_settings(*(args[key] for key in keys))) <= 0:
                        raise ValueError(label + " line settings must be positive")
        if not bumper_configured:
            missing.append("WALL_SWITCH_PIN_IDS")
        if self.wall_distance_mm is None:
            missing.append("COURSE_WALL_MAX_DISTANCE_MM")
        if self.wall_speed_rad_s is None:
            missing.append("COURSE_WALL_SPEED_RAD_S")
        if missing:
            raise ValueError("Configure course: " + ", ".join(missing))
        if not isfinite(self.wall_distance_mm) or self.wall_distance_mm <= 0:
            raise ValueError("Course wall approach distance must be positive and finite")
        if not isfinite(self.wall_speed_rad_s) or self.wall_speed_rad_s <= 0:
            raise ValueError("Course wall approach speed must be positive and finite")
        if not 0 < self.straight_error_mm < self.radius_mm or self.handoff_timeout_ms <= 0:
            raise ValueError("Invalid course distance or time tolerance")
        self.index = 0
        self.action = 0
        self.arrived = False
        self.active = None
        self.running = True

    def stop(self, reason="operator"):
        if self.active is not None:
            self.tasks[self.active].stop(reason)
            self.active = None
        self.running = False

    def _delta_mm(self, point):
        return (point[0] - self.shared.x_m * 1000,
                point[1] - self.shared.y_m * 1000)

    def _near(self, point):
        dx, dy = self._delta_mm(point)
        return dx * dx + dy * dy <= self.radius_mm * self.radius_mm

    def _start_action(self, kind, details):
        args = dict(details)
        self.target = args.pop("target_map_mm", None)
        self.wall_count = None
        task_name = kind
        if kind == "straight_until_wall":
            if self.shared.wall_pressed:
                raise RuntimeError("Bumper already pressed before wall approach")
            self.shared.clear_wall_flag()
            self.wall_count = self.shared.wall_event_count
            args["distance_mm"] = self.wall_distance_mm
            args["max_forward_speed_rad_s"] = self.wall_speed_rad_s
            task_name = "straight"
        elif kind == "back_to_line":
            task_name = "straight"

        if self.target is not None:
            # Use the GPS location for this leg. Projection preserves the
            # current heading and the sign of reverse travel.
            if self._near(self.target):
                return
            dx, dy = self._delta_mm(self.target)
            dy *= self.map_y_sign
            heading = self.shared.heading_rad
            along = dx * cos(heading) + dy * sin(heading)
            cross = dy * cos(heading) - dx * sin(heading)
            if args.get("backwards", False):
                along = -along
            if along <= 0 or abs(cross) >= self.radius_mm:
                raise RuntimeError("GPS target is outside the straight travel corridor")
            # Budget the stopping error within the circular GPS gate.
            remaining = (self.radius_mm ** 2 - cross ** 2) ** 0.5
            args["distance_mm"] = along
            args["allowable_error_mm"] = min(self.straight_error_mm, along / 2, remaining / 2)

        if task_name == "straight":
            args.setdefault("allowable_error_mm",
                            min(self.straight_error_mm, args["distance_mm"] / 2))
        if not self.shared.request_task(task_name, waypoint_index=self.index, task_args=args):
            raise RuntimeError("Course could not request " + task_name)
        self.active = task_name
        self.request_id = self.shared.requested_request_id
        self.started_ms = ticks_ms()

    def _drive_active(self):
        task = self.tasks[self.active]
        if self.wall_count is not None and self.shared.wall_event_count > self.wall_count:
            task.stop("wall_contact")
            self.shared.clear_wall_flag()
            self.active = None
            return

        elapsed = ticks_diff(ticks_ms(), self.started_ms)
        if self.shared.requested_request_id == self.request_id:
            if elapsed > 1000:
                raise RuntimeError(self.active + " did not claim its course request")
            return
        if self.shared.last_started_request_id != self.request_id:
            raise RuntimeError("%s failed to start: %s" % (self.active, task.error))

        if self.active in ("line", "imu"):
            _, position, actions = self.checkpoints[self.index + 1]
            if self._near(position):
                self.index += 1
                if actions:
                    task.stop("gps_handoff")
                    self.active = None
                    self.action = 0
                    self.arrived = True
                    return
            if not task.running:
                raise RuntimeError("%s ended before its GPS handoff: %s" %
                                   (self.active, task.error or getattr(task, "stop_reason", "")))
            if elapsed > self.handoff_timeout_ms:
                raise RuntimeError(self.active + " timed out before its GPS handoff")
            return

        if task.running:
            return
        if self.wall_count is not None:
            raise RuntimeError("Wall approach ended without a bumper event")
        if not task.completed or task.stop_reason != "complete":
            raise RuntimeError("%s failed: %s" % (self.active, task.error or task.stop_reason))
        if self.target is not None and not self._near(self.target):
            raise RuntimeError("Stopped short of GPS target %s" % (self.target,))
        self.active = None

    def update(self):
        """Advance at most one action or checkpoint per GPS sample."""
        if not self.running:
            return False
        label, position, actions = self.checkpoints[self.index]
        try:
            if not self.shared.gps_valid:
                raise RuntimeError("GPS position is invalid")
            if self.active is not None:
                self._drive_active()
                return False
            if not self.arrived and not self._near(position):
                raise RuntimeError("Position outside checkpoint radius")
            self.arrived = True
            if self.action == len(actions):
                self.index += 1
                self.action = 0
                self.arrived = False
                return False
            kind, args = actions[self.action]
            if kind == "shutdown":
                self.stop("course_complete")
                return True
            self._start_action(kind, args)
            self.action += 1
        except (ValueError, RuntimeError, TypeError, OSError, KeyError) as error:
            self.stop("course_error")
            raise RuntimeError("%s: %s" % (label, error))
        return False

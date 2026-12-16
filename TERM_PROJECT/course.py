"""Run the ordered checkpoint sequence using GPS and the existing behavior tasks."""
from math import cos, isfinite, sin
from time import ticks_diff, ticks_ms

from taskline import line_settings


TASK_FILES = {"imu": "taskIMU.py", "line": "taskline.py",
              "straight": "taskstraight.py", "turn": "taskturn.py"}


def action_parameters(kind, details):
    """Expand only the current action; keep the map in compact tuples."""
    if isinstance(details, dict):
        return dict(details)
    if kind == "turn":
        return {"desired_angle_deg": details[0]}
    if kind == "straight" or kind == "back_to_line":
        args = {"distance_mm": details[0]}
        if len(details) > 1 and details[1] is not None:
            args["target_map_mm"] = details[1]
        if len(details) > 2 and details[2]:
            args["backwards"] = True
        if len(details) > 3 and details[3] is not None:
            args["max_forward_speed_rad_s"] = details[3]
        return args
    return {}


class Course:
    def __init__(self, checkpoints, shared, tasks, radius_mm, straight_error_mm,
                 handoff_timeout_ms, wall_distance_mm, wall_speed_rad_s,
                 wall_task=None):
        self.checkpoints = checkpoints
        self.shared = shared
        self.tasks = tasks
        self.radius_mm = radius_mm
        self.straight_error_mm = straight_error_mm
        self.handoff_timeout_ms = handoff_timeout_ms
        self.wall_distance_mm = wall_distance_mm
        self.wall_speed_rad_s = wall_speed_rad_s
        self.wall_task = wall_task
        self.origin = checkpoints[0][1]
        self.running = False
        self.active = None
        self.trace = None

    def _log(self, text, *args):
        if self.trace is not None:
            self.trace("%s: " + text, self.checkpoints[self.index][0], *args)

    def validate(self, bumper_configured):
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

    def start(self, bumper_configured):
        self.validate(bumper_configured)
        self.index = 0
        self.action = 0
        self.arrived = False
        self.active = None
        self.handoff_wait_ms = None
        self.running = True

    def stop(self, reason="operator"):
        if self.active is not None:
            self.tasks[self.active].stop(reason)
            self.active = None
        self.running = False

    def _delta_mm(self, point):
        return (point[0] - self.origin[0] - self.shared.x_m * 1000,
                point[1] - self.origin[1] - self.shared.y_m * 1000)

    def _near(self, point):
        dx, dy = self._delta_mm(point)
        return dx * dx + dy * dy <= self.radius_mm * self.radius_mm

    def _start_action(self, kind, details):
        args = action_parameters(kind, details)
        self.target = args.pop("target_map_mm", None)
        self.wall_count = None
        self.wall_overflows = None
        task_name = kind
        if kind == "straight_until_wall":
            if self.shared.wall_pressed or (self.wall_task is not None and
                    any(not pin.value() for pin in self.wall_task.switch_pins)):
                raise RuntimeError("Bumper already pressed before wall approach")
            self.shared.clear_wall_flag()
            self.wall_count = self.shared.wall_event_count
            if self.wall_task is not None:
                self.wall_overflows = self.wall_task.event_queue.overflow_count
            args["distance_mm"] = self.wall_distance_mm
            args["max_forward_speed_rad_s"] = self.wall_speed_rad_s
            task_name = "straight"
        elif kind == "back_to_line":
            task_name = "straight"

        if self.target is not None:
            # Use the GPS location for this leg. Projection preserves the
            # current heading and the sign of reverse travel.
            if self._near(self.target):
                self._log("taskstraight.py skipped; GPS target already within radius")
                return
            dx, dy = self._delta_mm(self.target)
            heading = self.shared.heading_rad
            along = dx * cos(heading) + dy * sin(heading)
            cross = dy * cos(heading) - dx * sin(heading)
            if args.get("backwards", False):
                along = -along
            if along <= 0 or abs(cross) >= self.radius_mm:
                raise RuntimeError("GPS target is outside the straight travel corridor "
                                   "(ahead %.0f mm, cross %.0f mm)" % (along, cross))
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
        self.trace_started = False
        self.trace_stage = None
        if self.trace is not None:
            name = TASK_FILES[task_name]
            if kind == "straight_until_wall":
                self._log("request %s: wall approach, limit %.0f mm", name, args["distance_mm"])
            elif task_name == "straight":
                self._log("request %s: %s %.0f mm", name,
                          "reverse" if args.get("backwards") else "forward", args["distance_mm"])
            elif task_name == "turn":
                self._log("request %s: pivot %+.1f deg", name, args["desired_angle_deg"])
            else:
                self._log("request %s: %.1f rad/s", name, args["base_speed"])

    def _drive_active(self):
        task = self.tasks[self.active]
        if (self.wall_overflows is not None and
                self.wall_task.event_queue.overflow_count != self.wall_overflows):
            raise RuntimeError("Bumper event queue overflowed during wall approach")
        if self.wall_count is not None and self.shared.wall_event_count > self.wall_count:
            task.stop("wall_contact")
            self.shared.clear_wall_flag()
            self.active = None
            self._log("taskwall.py contact on switch %s; approach stopped",
                      self.shared.wall_last_switch)
            return

        elapsed = ticks_diff(ticks_ms(), self.started_ms)
        if self.shared.requested_request_id == self.request_id:
            if elapsed > 1000:
                raise RuntimeError(self.active + " did not claim its course request")
            return
        if self.shared.last_started_request_id != self.request_id:
            raise RuntimeError("%s failed to start: %s" % (self.active, task.error))

        if self.trace is not None:
            if not self.trace_started:
                self.trace_started = True
                self._log("%s started", TASK_FILES[self.active])
            if self.active == "imu" and task.running and task.state != self.trace_stage:
                self.trace_stage = task.state
                self._log("taskIMU.py %s", task.STATE_NAMES[task.state])
            elif (self.active == "straight" and task.running and
                  task.state == task.S_SETTLE and self.trace_stage != task.state):
                self.trace_stage = task.state
                self._log("taskstraight.py settling")

        if self.active in ("line", "imu"):
            _, position, actions = self.checkpoints[self.index + 1]
            if self._near(position) and (self.active != "imu" or
                    task.state == task.FOLLOW_TARGET):
                self.index += 1
                if actions:
                    task.stop("gps_handoff")
                    self._log("GPS handoff from %s", TASK_FILES[self.active])
                    self.active = None
                    self.action = 0
                    self.arrived = True
                    return
                self._log("GPS pass; continuing %s", TASK_FILES[self.active])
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
        self._log("%s complete", TASK_FILES[self.active])
        self.active = None

    def update(self):
        """Advance at most one action or checkpoint per GPS sample."""
        if not self.running:
            return False
        label, position, actions = self.checkpoints[self.index]
        try:
            if not self.shared.gps_valid:
                raise RuntimeError("GPS.py position is invalid: " +
                                   (self.shared.gps_error or "no valid pose"))
            if self.active is not None:
                self._drive_active()
                return False
            if not self.arrived:
                if not self._near(position):
                    dx, dy = self._delta_mm(position)
                    raise RuntimeError("Position outside checkpoint radius "
                                       "(dx %.0f mm, dy %.0f mm)" % (dx, dy))
                self.arrived = True
                self._log("GPS checkpoint %d/%d reached", self.index + 1, len(self.checkpoints))
            if self.action == len(actions):
                self.index += 1
                self.action = 0
                self.arrived = False
                return False
            kind, args = actions[self.action]
            if kind == "shutdown":
                self.stop("course_complete")
                self._log("finish reached; stopping")
                return True
            # Let measured wheel speeds reach rest before pivoting, and let
            # the switch task consume pending edges before arming a wall hit.
            turn = self.tasks["turn"]
            waiting = (kind == "turn" and any(abs(data.measured_speed_rad_s) > .5
                       for data in (turn.left_data, turn.right_data)))
            if kind == "straight_until_wall" and self.wall_task is not None:
                waiting = self.wall_task.event_queue.any()
            if waiting:
                now = ticks_ms()
                if self.handoff_wait_ms is None:
                    self.handoff_wait_ms = now
                    self._log("waiting for %s", "wheel rest" if kind == "turn" else "wall input")
                elif ticks_diff(now, self.handoff_wait_ms) >= 1000:
                    raise RuntimeError("Wheel or wall input did not settle")
                return False
            self.handoff_wait_ms = None
            self._start_action(kind, args)
            self.action += 1
        except (ValueError, RuntimeError, TypeError, OSError, KeyError) as error:
            self.stop("course_error")
            raise RuntimeError("%s: %s" % (label, error))
        return False

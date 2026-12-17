"""Map dead reckoning and cooperative control of the course."""

from math import atan2, cos, degrees, isfinite, pi, radians, sin
from time import ticks_diff, ticks_ms

GPS_PERIOD_MS = 20
MAP_ORIGIN_MM = (100, 800)

CP1 = (1300, 600)
CP2 = (2075, 800)
CAGE_ENTRY = (2000, 475)
CAGE_LINE = (1775, 475)
CAGE_EXIT = (1775, 225)
CP3 = (1775, 100)
CP4A = (1300, 100)
CP4B = (1100, 300)
CP4C = (1300, 500)
CP4D = (1500, 300)
CP5 = (1100, 100)
CP6 = (200, 100)
CP7 = (400, 500)

# X increases right and Y increases up on the 25 mm track grid.
# Each row completes before the following row can request the wheels.
# "toward_mm" derives a relative CCW turn from the live position and heading.
# Nominal CP1 -> CP2 is 14.47 deg / 800.391 mm. CP2 -> cage is 333.631 mm.
# Nominal CP6 -> CP7 and CP7 -> CP8 are 447.214 and 424.264 mm.
TRACK_WAYPOINTS = (
    ("imu", {"lane_change": True, "until_mm": CP1}),
    ("turn", {"toward_mm": CP2}),
    ("straight", {"target_map_mm": CP2}),
    ("turn", {"toward_mm": CAGE_ENTRY}),
    ("straight", {"target_map_mm": CAGE_ENTRY}),
    ("turn", {"heading_deg": 180}),
    # SwitchDriver contact ends the approach. GPS backs up 100 mm, then turns
    # 90 deg CCW. The expected post-backup position is near CAGE_LINE.
    ("wall", {"distance_mm": 500, "exit_mm": CAGE_LINE}),
    ("straight", {"target_map_mm": CAGE_EXIT, "allowable_error_mm": 45}),
    ("turn", {"heading_deg": 0}),
    ("straight", {"distance_mm": 300}),
    ("straight", {"distance_mm": 300, "backwards": True}),
    ("turn", {"toward_mm": CP3}),
    ("straight", {"target_map_mm": CP3}),
    ("turn", {"toward_mm": CP4A}),
    ("straight", {"target_map_mm": CP4A}),
    ("imu", {"via_mm": (CP4B, CP4C, CP4D), "until_mm": CP4A}),
    ("turn", {"toward_mm": CP5}),
    ("straight", {"target_map_mm": CP5}),
    ("imu", {"until_mm": CP6}),
    ("turn", {"toward_mm": CP7}),
    ("straight", {"target_map_mm": CP7}),
    ("turn", {"toward_mm": MAP_ORIGIN_MM}),
    ("straight", {"target_map_mm": MAP_ORIGIN_MM}),
)


class GPS:
    WHEEL_RADIUS_M = 0.035
    FORWARD_SIGN = -1
    REQUEST_TIMEOUT_MS = 1000
    LINE_TIMEOUT_MS = 55_000
    LINE_RADIUS_MM = 30
    VIA_RADIUS_MM = 75
    SETTLE_SPEED_RAD_S = 0.45
    LINE_SETTLE_MS = 100
    SETTLE_TIMEOUT_MS = 1200
    WALL_STOP_MS = 120
    WALL_BACKUP_MM = 100
    WALL_BACKUP_ERROR_MM = 5
    WALL_TURN_DEG = 90
    MAX_OBSERVER_OFFSET_M = 0.001

    def __init__(self, imu, left_observer, right_observer, shared, wheels,
                 waypoints=TRACK_WAYPOINTS, origin_mm=MAP_ORIGIN_MM,
                 initial_heading_rad=0.0):
        self.imu = imu
        self.left_observer = left_observer
        self.right_observer = right_observer
        self.shared = shared
        self.wheels = wheels
        self.waypoints = tuple(waypoints)
        self.origin_mm = origin_mm
        self.initial_heading_rad = initial_heading_rad
        self.wheel_radius_m = self.WHEEL_RADIUS_M
        self.forward_sign = self.FORWARD_SIGN
        self.x_m, self.y_m = origin_mm[0] / 1000, origin_mm[1] / 1000
        self._yaw_rate = 0.0
        self.tasks = {}
        self.running = False
        self.completed = False
        self.error = None
        self.index = 0
        self.action = None
        self.recovery = None
        self.line_brake_ms = None

    @staticmethod
    def _wrap_pi(angle):
        return (angle + pi) % (2 * pi) - pi

    def _sample_imu(self):
        heading, yaw = self.imu.heading_and_yaw_rate_rad()
        if not isfinite(heading) or not isfinite(yaw):
            raise ValueError("Invalid IMU heading or yaw rate")
        self._yaw_rate = yaw
        return heading

    def heading_rad(self):
        """Raw chassis heading from the most recent shared IMU sample."""
        return self.shared.imu_heading_rad

    def yaw_rate_rad_s(self):
        return self._yaw_rate

    def _wheel_position_m(self, observer):
        measured = observer.get_displacement_rad()
        correction = (observer.position_rad - measured) * self.wheel_radius_m
        bound = self.MAX_OBSERVER_OFFSET_M
        return measured * self.wheel_radius_m + max(-bound, min(bound, correction))

    def _mean_wheel_position_m(self):
        return 0.5 * (self._wheel_position_m(self.left_observer) +
                      self._wheel_position_m(self.right_observer))

    def start(self, tasks):
        if self.running:
            raise RuntimeError("GPS is already running")
        if self.shared.wall_pressed or self.shared.wall:
            raise RuntimeError("Release the bumper before starting")
        self.tasks = tasks
        heading = self._sample_imu()
        self.imu_zero = heading - self.initial_heading_rad
        self.previous_heading = self.initial_heading_rad
        self.previous_wheel_m = self._mean_wheel_position_m()
        self.x_m, self.y_m = self.origin_mm[0] / 1000, self.origin_mm[1] / 1000
        self.shared.update_position(self.x_m, self.y_m, self.previous_heading, heading)
        self.index = 0
        self.action = self.recovery = self.line_brake_ms = None
        self.completed = False
        self.error = None
        self.running = True

    def _update_position(self):
        raw_heading = self._sample_imu()
        heading = self._wrap_pi(raw_heading - self.imu_zero)
        wheel_m = self._mean_wheel_position_m()
        if self.action != "turn":
            travel = self.forward_sign * (wheel_m - self.previous_wheel_m)
            if travel:
                midpoint = self.previous_heading + 0.5 * self._wrap_pi(heading - self.previous_heading)
                self.x_m += travel * cos(midpoint)
                self.y_m += travel * sin(midpoint)
        # Refresh both baselines during an in-place turn.
        self.previous_wheel_m = wheel_m
        self.previous_heading = heading
        self.shared.update_position(self.x_m, self.y_m, heading, raw_heading)

    def get_coordinates(self):
        return self.x_m, self.y_m

    def _near(self, point_mm, radius_mm):
        dx = self.x_m * 1000 - point_mm[0]
        dy = self.y_m * 1000 - point_mm[1]
        return dx * dx + dy * dy <= radius_mm * radius_mm

    def _request(self, name, args, now):
        if not self.shared.request_task(name, args):
            raise RuntimeError("Could not request " + name)
        self.action = name
        self.phase_ms = now
        self.line_brake_ms = None

    def _begin_waypoint(self, now):
        name, args = self.waypoints[self.index]
        if name == "imu":
            self.line_target = args["until_mm"]
            self.line_via = args.get("via_mm", ())
            self.line_via_index = 0
            self._request(name, {"lane_change": args.get("lane_change", False)}, now)
        elif name == "turn":
            if "desired_angle_deg" in args:
                angle = args["desired_angle_deg"]
            else:
                if "toward_mm" in args:
                    x, y = args["toward_mm"]
                    goal = atan2(y - self.y_m * 1000, x - self.x_m * 1000)
                else:
                    goal = radians(args["heading_deg"])
                angle = degrees(self._wrap_pi(goal - self.shared.heading_rad))
            self._request(name, {"desired_angle_deg": angle}, now)
        elif name == "wall":
            self._request("straight", {"distance_mm": args["distance_mm"],
                                       "until_wall": True}, now)
        else:
            self._request(name, args, now)

    def _request_claimed(self, task, now):
        if self.shared.requested_task == self.action:
            if ticks_diff(now, self.phase_ms) >= self.REQUEST_TIMEOUT_MS:
                raise RuntimeError(self.action + " did not claim its request")
            return False
        if self.shared.last_started_task != self.action:
            raise RuntimeError("%s failed to start (%s)" % (self.action, task.error))
        return True

    def _line_done(self, task, now):
        if self.line_brake_ms is not None:
            if self._wheels_settled():
                if self.line_still_ms is None:
                    self.line_still_ms = now
                elif ticks_diff(now, self.line_still_ms) >= self.LINE_SETTLE_MS:
                    if not self._near(self.line_target, self.LINE_RADIUS_MM):
                        raise RuntimeError("Line endpoint outside GPS radius after braking")
                    task.stop("gps_handoff")
                    return True
            else:
                self.line_still_ms = None
            if ticks_diff(now, self.line_brake_ms) >= self.SETTLE_TIMEOUT_MS:
                raise RuntimeError("Line wheels did not settle")
            return False

        if not task.running:
            raise RuntimeError("Line following ended early (%s)" % (task.error or task.stop_reason))
        if ticks_diff(now, self.phase_ms) >= self.LINE_TIMEOUT_MS:
            raise RuntimeError("GPS line waypoint timed out")
        if task.state != task.FOLLOW_TARGET or not task.on_line:
            return False
        if self.line_via_index < len(self.line_via):
            if self._near(self.line_via[self.line_via_index], self.VIA_RADIUS_MM):
                self.line_via_index += 1
        elif self._near(self.line_target, 0.75 * self.LINE_RADIUS_MM):
            task.stop("gps_handoff", brake=True)
            self.line_brake_ms = now
            self.line_still_ms = None
        return False

    def _motion_done(self, now):
        task = self.tasks[self.action]
        if not self._request_claimed(task, now):
            return False
        if self.action == "imu":
            return self._line_done(task, now)
        if task.running:
            return False
        if not task.completed or task.stop_reason != "complete":
            raise RuntimeError("%s ended early (%s)" % (self.action, task.error or task.stop_reason))
        return True

    def _wheels_settled(self):
        left, right = self.wheels
        speed = max(abs(left.measured_speed_rad_s), abs(right.measured_speed_rad_s))
        return speed <= self.SETTLE_SPEED_RAD_S

    def _advance(self):
        self.index += 1
        self.action = None

    def _begin_wall_recovery(self, now):
        self.expected_wall = (self.index < len(self.waypoints) and
                              self.waypoints[self.index][0] == "wall" and
                              self.action == "straight")
        if self.action is not None:
            self.tasks[self.action].stop("wall_contact")
        for wheel in self.wheels:
            wheel.brake_at_zero = True
        self.shared.wall = False
        self.action = None
        self.recovery = "brake"
        self.phase_ms = now

    def _service_wall(self, now):
        if self.shared.wall:
            raise RuntimeError("Second bumper contact during recovery")
        if self.recovery == "brake":
            elapsed = ticks_diff(now, self.phase_ms)
            if elapsed >= self.WALL_STOP_MS and self._wheels_settled():
                self._request("straight", {
                    "distance_mm": self.WALL_BACKUP_MM,
                    "allowable_error_mm": self.WALL_BACKUP_ERROR_MM,
                    "backwards": True,
                }, now)
                self.recovery = "backup"
            elif elapsed >= self.SETTLE_TIMEOUT_MS:
                raise RuntimeError("Wheels did not settle at the wall")
        elif self._motion_done(now):
            if self.shared.wall_pressed:
                raise RuntimeError("Bumper remained pressed during wall recovery")
            if self.recovery == "backup":
                if self.expected_wall and not self._near(
                        self.waypoints[self.index][1]["exit_mm"], self.VIA_RADIUS_MM):
                    raise RuntimeError("Wall backup ended outside the cage line corridor")
                self._request("turn", {"desired_angle_deg": self.WALL_TURN_DEG}, now)
                self.recovery = "turn"
            else:
                self.recovery = None
                if not self.expected_wall:
                    raise RuntimeError("Unexpected bumper contact; recovery completed")
                self._advance()

    def service_contact(self):
        """Cut the active wheel requests as soon as the wall task latches a press."""
        if self.recovery is None and (self.shared.wall or self.shared.wall_pressed):
            self._begin_wall_recovery(ticks_ms())
        elif self.recovery is not None and self.shared.wall:
            self.error = "Second bumper contact during recovery"
            self.stop("wall_contact")

    def update(self):
        if not self.running:
            return
        try:
            self._update_position()
            now = ticks_ms()
            if self.recovery is not None:
                self._service_wall(now)
            elif self.shared.wall or self.shared.wall_pressed:
                self._begin_wall_recovery(now)
            elif self.action is not None:
                if self._motion_done(now):
                    self._advance()
            elif self.index < len(self.waypoints):
                self._begin_waypoint(now)
            else:
                self.completed = True
                self.running = False
        except Exception as exc:
            self.error = str(exc)
            self.stop("gps_error")

    def stop(self, reason="operator"):
        if self.action is not None:
            self.tasks[self.action].stop(reason)
        for wheel in self.wheels:
            wheel.velocity_setpoint = 0.0
            wheel.brake_at_zero = False
        self.shared.gps_valid = False
        self.running = False
        self.action = None
        self.recovery = None

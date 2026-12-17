"""Map dead reckoning and cooperative control of the course."""

from math import atan2, cos, degrees, isfinite, pi, radians, sin, sqrt
from time import ticks_diff, ticks_ms

GPS_PERIOD_MS = 20
MAP_ORIGIN_MM = (100, 800)

LANE_DEPARTURE_MM = (400, 800)
LANE_REACQUIRE_Y_MM = 600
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
CP8 = MAP_ORIGIN_MM

# X increases right and Y increases up on the 25 mm track grid.
# Each row completes before the following row can request the wheels.
# "toward_mm" derives a relative CCW turn from the live position and heading.
# Follow the tape through CP1 and around the bend to CP2.
# Nominal CP6 -> CP7 and CP7 -> CP8 are 447.214 and 424.264 mm.
CAGE_TEST_WAYPOINTS = (
    ("turn", {"toward_mm": CAGE_ENTRY, "angle_tolerance_deg": 1.5}),
    ("straight", {"target_map_mm": CAGE_ENTRY, "extend_mm": -50, "allowable_error_mm": 20}),
    ("turn", {"toward_mm": CAGE_LINE, "angle_tolerance_deg": 1.5}),
    # CAGE_LINE is the alignment point after backing away from the wall.
    # PC12 must trigger within the bounded approach.
    ("wall", {"distance_mm": 400, "max_forward_speed_rad_s": 2.0,
              "exit_mm": CAGE_LINE}),
)
CP2_TEST_WAYPOINTS = (
    ("imu", {"lane_change": True, "depart_at_mm": LANE_DEPARTURE_MM,
             "reacquire_at_y_mm": LANE_REACQUIRE_Y_MM, "via_mm": (CP1,),
             "until_mm": CP2, "stop_on_pass": True, "cp2_lateral_limit_mm": 100}),
)
LAUNCH_TO_CAGE_WAYPOINTS = CP2_TEST_WAYPOINTS + CAGE_TEST_WAYPOINTS
TRACK_WAYPOINTS = LAUNCH_TO_CAGE_WAYPOINTS + (
    # Align to the gate from the live post-backup pose.
    ("turn", {"toward_mm": CAGE_EXIT, "angle_tolerance_deg": 1.5}),
    ("straight", {"target_map_mm": CAGE_EXIT}),
    ("turn", {"heading_deg": 0, "angle_tolerance_deg": 1.5}),
    ("straight", {"distance_mm": 300}),
    ("straight", {"distance_mm": 300, "backwards": True}),
    ("turn", {"toward_mm": CP3, "angle_tolerance_deg": 1.5}),
    ("straight", {"target_map_mm": CP3}),
    ("turn", {"toward_mm": CP4A, "angle_tolerance_deg": 1.0}),
    ("straight", {"target_map_mm": CP4A, "allowable_error_mm": 75}),
    ("imu", {"via_mm": (CP4B, CP4C, CP4D), "until_mm": CP4A,
             "cp4_entry_anchor": True}),
    ("turn", {"toward_mm": CP5, "angle_tolerance_deg": 1.5}),
    ("straight", {"target_map_mm": CP5}),
    ("imu", {"until_mm": CP6, "radius_mm": 10, "stop_on_pass": True,
             "centroid_deadband_mm": 2.0, "cruise_rad_s": 4.0}),
    ("turn", {"toward_mm": CP7, "angle_tolerance_deg": 1.0}),
    ("straight", {"target_map_mm": CP7}),
    ("turn", {"toward_mm": CP8, "angle_tolerance_deg": 1.0}),
    ("straight", {"target_map_mm": CP8}),
)


class GPS:
    WHEEL_RADIUS_M = 0.035
    FORWARD_SIGN = -1
    REQUEST_TIMEOUT_MS = 1000
    LINE_TIMEOUT_MS = 55_000
    LINE_RADIUS_MM = 30
    LINE_APPROACH_MM = 180.0
    LINE_APPROACH_RAD_S = 1.1
    LINE_MIN_PROGRESS_MM = 12.0
    LINE_PROGRESS_TIMEOUT_MS = 5000
    LINE_HEADING_CHANGE_RAD = radians(0.5)
    LINE_WHEEL_TURN_WITHOUT_HEADING_M = 0.140 * radians(15)
    CP2_TAPE_RUN_M = 0.075
    CP2_HEADING_LIMIT_RAD = radians(20)
    CP4_ENTRY_HEADING_LIMIT_RAD = radians(15)
    CP4_ENTRY_X_WINDOW_M = 0.035
    NAV_TRIM_PULSE_MS = 60
    NAV_TRIM_BRAKE_MS = 240
    VIA_RADIUS_MM = 75
    SETTLE_SPEED_RAD_S = 0.45
    LINE_SETTLE_MS = 100
    LINE_SETTLE_DRIFT_M = 0.0005
    SETTLE_TIMEOUT_MS = 1200
    WALL_STOP_MS = 120
    WALL_BACKUP_MM = 50
    WALL_BACKUP_ERROR_MM = 5
    WALL_TURN_DEG = 90
    MAX_OBSERVER_OFFSET_M = 0.001

    def __init__(self, imu, left_observer, right_observer, shared, wheels,
                 waypoints=TRACK_WAYPOINTS, origin_mm=MAP_ORIGIN_MM,
                 initial_heading_rad=0.0, recover_on_wall=True,
                 recover_unexpected_wall=True):
        self.imu = imu
        self.left_observer = left_observer
        self.right_observer = right_observer
        self.shared = shared
        self.wheels = wheels
        self.waypoints = tuple(waypoints)
        self.origin_mm = origin_mm
        self.initial_heading_rad = initial_heading_rad
        self.recover_on_wall = recover_on_wall
        self.recover_unexpected_wall = recover_unexpected_wall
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
        left = self._wheel_position_m(self.left_observer)
        right = self._wheel_position_m(self.right_observer)
        self.wheel_difference_m = right - left
        return 0.5 * (left + right)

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
        self.wall_contact_m = None
        self.wall_backup_mm = None
        self.wall_turn_deg = None
        self.running = True

    def continue_route(self, waypoints):
        """Extend a completed route without resetting position or heading."""
        if self.running or self.error is not None or not self.completed or not self.shared.gps_valid:
            raise RuntimeError("GPS must complete the first segment before continuing")
        if self.shared.wall or self.shared.wall_pressed:
            raise RuntimeError("Bumper contact while stopped at the route handoff")
        if waypoints[:self.index] != self.waypoints or len(waypoints) <= self.index:
            raise ValueError("Continuation must extend the completed route")
        self.waypoints = waypoints
        self.completed = False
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
            self.line_radius_mm = float(args.get("radius_mm", self.LINE_RADIUS_MM))
            if not isfinite(self.line_radius_mm) or self.line_radius_mm <= 0:
                raise ValueError("Line endpoint radius must be positive")
            self.line_via = args.get("via_mm", ())
            self.line_via_index = 0
            self.line_stop_on_pass = args.get("stop_on_pass", False)
            self.cp2_lateral_limit_mm = args.get("cp2_lateral_limit_mm", 0)
            self.cp2_tape_start_x = None
            self.cp2_anchor_pending = False
            self.cp4_entry_anchor = args.get("cp4_entry_anchor", False)
            self.cp4_entry_samples = 0
            if self.line_stop_on_pass:
                dx = self.line_target[0] - self.x_m * 1000
                dy = self.line_target[1] - self.y_m * 1000
                length = sqrt(dx * dx + dy * dy)
                self.line_axis_x, self.line_axis_y = (dx / length, dy / length) if length else (0.0, 0.0)
                self.line_remaining_mark_mm = length
                self.line_progress_ms = now
                self.line_heading_reference = self.shared.heading_rad
                self.line_wheel_reference_m = self.wheel_difference_m
            request = {"lane_change": args.get("lane_change", False)}
            if "depart_at_mm" in args:
                request["depart_at_mm"] = args["depart_at_mm"]
            if "reacquire_at_y_mm" in args:
                request["reacquire_at_y_mm"] = args["reacquire_at_y_mm"]
            for option in ("centroid_deadband_mm", "cruise_rad_s"):
                if option in args:
                    request[option] = args[option]
            self._request(name, request, now)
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
            request = {"desired_angle_deg": angle}
            if "angle_tolerance_deg" in args:
                request["angle_tolerance_deg"] = args["angle_tolerance_deg"]
                request["trim_pulse_ms"] = self.NAV_TRIM_PULSE_MS
                request["trim_brake_ms"] = self.NAV_TRIM_BRAKE_MS
            if "timeout_ms" in args:
                request["timeout_ms"] = args["timeout_ms"]
            self._request(name, request, now)
        elif name == "straight" and "extend_mm" in args:
            x_mm, y_mm = args["target_map_mm"]
            dx = x_mm - 1000 * self.x_m
            dy = y_mm - 1000 * self.y_m
            distance_mm = sqrt(dx * dx + dy * dy)
            if distance_mm == 0:
                raise ValueError("Cannot extend a straight approach without a direction")
            scale = args["extend_mm"] / distance_mm
            request = args.copy()
            del request["extend_mm"]
            request["target_map_mm"] = (x_mm + dx * scale, y_mm + dy * scale)
            self._request(name, request, now)
        elif name == "wall":
            request = {"distance_mm": args["distance_mm"], "until_wall": True}
            if "max_forward_speed_rad_s" in args:
                request["max_forward_speed_rad_s"] = args["max_forward_speed_rad_s"]
            self._request("straight", request, now)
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
                if (self.line_still_ms is None or
                        abs(self.x_m - self.line_still_x) +
                        abs(self.y_m - self.line_still_y) > self.LINE_SETTLE_DRIFT_M):
                    self.line_still_ms = now
                    self.line_still_x, self.line_still_y = self.x_m, self.y_m
                elif ticks_diff(now, self.line_still_ms) >= self.LINE_SETTLE_MS:
                    if self.cp2_anchor_pending:
                        self._apply_cp2_anchor()
                    if not self._near(self.line_target, self.line_radius_mm):
                        raise RuntimeError("Line endpoint outside %.1f mm GPS radius after braking" %
                                           self.line_radius_mm)
                    task.stop("gps_handoff")
                    return True
            else:
                self.line_still_ms = None
            if ticks_diff(now, self.line_brake_ms) >= self.SETTLE_TIMEOUT_MS:
                raise RuntimeError("Line wheels did not settle")
            return False

        dx = self.line_target[0] - self.x_m * 1000
        dy = self.line_target[1] - self.y_m * 1000
        error_sq = dx * dx + dy * dy
        in_radius = error_sq <= self.line_radius_mm * self.line_radius_mm
        following = task.state == task.FOLLOW_TARGET and task.on_line
        if self.cp4_entry_anchor:
            self._confirm_cp4_entry(following)
        if self.cp2_lateral_limit_mm:
            if not following:
                self.cp2_tape_start_x = None
            elif self.cp2_tape_start_x is None:
                self.cp2_tape_start_x = self.x_m
        if not task.running:
            raise RuntimeError("Line following ended early (%s)" % (task.error or task.stop_reason))
        if ticks_diff(now, self.phase_ms) >= self.LINE_TIMEOUT_MS:
            raise RuntimeError("GPS line waypoint timed out")
        passed = False
        if self.line_stop_on_pass:
            delta_heading = self._wrap_pi(self.shared.heading_rad - self.line_heading_reference)
            if abs(delta_heading) >= self.LINE_HEADING_CHANGE_RAD:
                self.line_heading_reference = self.shared.heading_rad
                self.line_wheel_reference_m = self.wheel_difference_m
            elif abs(self.wheel_difference_m - self.line_wheel_reference_m) >= self.LINE_WHEEL_TURN_WITHOUT_HEADING_M:
                raise RuntimeError("IMU heading stayed flat while the wheel encoders indicated a turn")
            remaining = dx * self.line_axis_x + dy * self.line_axis_y
            passed = (dx if self.cp2_lateral_limit_mm else remaining) <= 0.0
            if passed and self.line_via_index < len(self.line_via):
                raise RuntimeError("Passed line target before confirming its preceding checkpoint")
            if passed and (not in_radius or not following):
                if not self._can_anchor_cp2(dx, dy):
                    raise RuntimeError("Passed line target: GPS error %.1f mm (limit %.1f), confirmed tape %s" %
                                       (sqrt(error_sq), self.line_radius_mm, following))
                self.cp2_anchor_pending = True
            if self.line_remaining_mark_mm - remaining >= self.LINE_MIN_PROGRESS_MM:
                self.line_remaining_mark_mm = remaining
                self.line_progress_ms = now
            elif not passed and ticks_diff(now, self.line_progress_ms) >= self.LINE_PROGRESS_TIMEOUT_MS:
                raise RuntimeError("Line follow made less than 12 mm progress in 5 s")
        if not following:
            return False
        if self.line_via_index < len(self.line_via):
            if self._near(self.line_via[self.line_via_index], self.VIA_RADIUS_MM):
                self.line_via_index += 1
        else:
            brake_radius = 0.75 * self.line_radius_mm
            if passed or error_sq <= brake_radius * brake_radius:
                task.stop("gps_handoff", brake=True)
                self.line_brake_ms = now
                self.line_still_ms = None
            elif self.line_stop_on_pass:
                approach_sq = dx * dx if abs(dy) <= self.cp2_lateral_limit_mm else error_sq
                if approach_sq < self.LINE_APPROACH_MM * self.LINE_APPROACH_MM:
                    fraction = sqrt(approach_sq) / self.LINE_APPROACH_MM
                    speed = self.LINE_APPROACH_RAD_S
                    task.limit_line_speed(speed + (task.cruise_speed - speed) * fraction)
        return False

    def _can_anchor_cp2(self, dx, dy):
        return (self.cp2_lateral_limit_mm > 0 and self.cp2_tape_start_x is not None and
                self.x_m - self.cp2_tape_start_x >= self.CP2_TAPE_RUN_M and
                abs(self.shared.heading_rad) <= self.CP2_HEADING_LIMIT_RAD and
                abs(dx) <= self.line_radius_mm and abs(dy) <= self.cp2_lateral_limit_mm)

    def _apply_cp2_anchor(self):
        dx = self.line_target[0] - self.x_m * 1000
        dy = self.line_target[1] - self.y_m * 1000
        if not self._can_anchor_cp2(dx, dy):
            raise RuntimeError("CP2 pose moved outside the correction window after braking")
        self.y_m = self.line_target[1] / 1000
        self.shared.update_position(self.x_m, self.y_m, self.shared.heading_rad,
                                    self.shared.imu_heading_rad)

    def _confirm_cp4_entry(self, following):
        west_error = self._wrap_pi(self.shared.heading_rad - pi)
        if (abs(self.x_m - CP4A[0] / 1000) > self.CP4_ENTRY_X_WINDOW_M or
                not self._near(CP4A, self.VIA_RADIUS_MM) or
                abs(west_error) > self.CP4_ENTRY_HEADING_LIMIT_RAD):
            self.cp4_entry_anchor = False
            return
        self.cp4_entry_samples = self.cp4_entry_samples + 1 if following else 0
        if self.cp4_entry_samples >= 3:
            self.cp4_entry_anchor = False
            if abs(self.y_m * 1000 - CP4A[1]) > self.line_radius_mm:
                # The westbound approach tape establishes CP4A's map Y.
                self.y_m = CP4A[1] / 1000
                self.shared.update_position(self.x_m, self.y_m, self.shared.heading_rad,
                                            self.shared.imu_heading_rad)

    def _motion_done(self, now):
        task = self.tasks[self.action]
        if not self._request_claimed(task, now):
            return False
        if self.action == "imu":
            return self._line_done(task, now)
        if task.running:
            return False
        if not task.completed or task.stop_reason != "complete":
            if self.action == "turn" and task.error == "Turn maneuver timed out":
                progress = degrees(task.turn_progress_rad)
                raise RuntimeError("Turn timed out: target %.2f deg, reached %.2f deg, remaining %.2f deg" %
                                   (task.desired_angle_deg, progress, task.desired_angle_deg - progress))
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
        if not self.recover_on_wall:
            self.error = "Bumper contact during the CP2 test"
            self.stop("wall_contact")
            return
        self.expected_wall = (self.index < len(self.waypoints) and
                              self.waypoints[self.index][0] == "wall" and
                              self.action == "straight")
        if not self.expected_wall and not self.recover_unexpected_wall:
            self.error = "Bumper contact before the cage wall approach"
            self.stop("wall_contact")
            return
        self.wall_contact_m = self.get_coordinates()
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
                self.wall_backup_start_x = self.x_m
                self.wall_backup_start_y = self.y_m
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
                dx = self.x_m - self.wall_backup_start_x
                dy = self.y_m - self.wall_backup_start_y
                self.wall_backup_mm = 1000 * sqrt(dx * dx + dy * dy)
                if self.expected_wall and not self._near(
                        self.waypoints[self.index][1]["exit_mm"], self.VIA_RADIUS_MM):
                    raise RuntimeError("Wall backup ended outside the cage line corridor")
                self._request("turn", {"desired_angle_deg": self.WALL_TURN_DEG,
                                       "trim_pulse_ms": self.NAV_TRIM_PULSE_MS,
                                       "trim_brake_ms": self.NAV_TRIM_BRAKE_MS}, now)
                self.recovery = "turn"
            else:
                self.wall_turn_deg = degrees(self.tasks["turn"].turn_progress_rad)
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
            self.error = exc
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

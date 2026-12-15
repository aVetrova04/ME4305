""" GPS posts one request at a time.  The matching task
claims the request with begin_task(), and
releases wheel ownership with complete_task().
"""

class SharedData:
    TASK_NAMES = ("line", "imu", "straight", "turn")

    def __init__(self):
        # GPS output. Coordinates are metres in the launch frame: +x is the
        # launch heading and +y is left for a positive/CCW heading.
        self.x_m = 0.0
        self.y_m = 0.0
        self.heading_rad = 0.0
        self.imu_heading_rad = 0.0
        self.gps_valid = False
        self.gps_error = None

        # Exactly one pending request and one active behavior are permitted.
        self.requested_task = None
        self.requested_waypoint = -1
        self.requested_args = None
        self.request_sequence = 0
        self.requested_request_id = 0
        self.active_task = None
        self.active_args = None
        self.active_waypoint = -1
        self.active_request_id = 0
        # Monotonic acknowledgements let GPS count actual task starts rather
        # than merely counting requests that might never be accepted.
        self.last_started_request_id = 0
        self.last_started_waypoint = -1
        self.last_cancelled_request_id = 0
        self.last_cancelled_waypoint = -1
        self.last_completed_task = None
        self.last_task_error = None

        # Individual flags make the request state visible to task generators
        # and to a higher-level Dictator/debug interface.
        self.go_line = False
        self.go_imu = False
        self.go_straight = False
        self.go_turn = False

        # Sticky wall/bump event published by TaskWall.  The sensor task never
        # clears this automatically; a consumer acknowledges it explicitly.
        self.wall = False
        self.wall_pressed = False
        self.wall_event_count = 0
        self.wall_last_switch = None
        self.wall_last_event = None

    @property
    def wall_flag(self):
        """Alias for the sticky wall event flag."""
        return self.wall

    @wall_flag.setter
    def wall_flag(self, value):
        self.wall = bool(value)

    def raise_wall_event(self, switch_id=None, encoded_event=None):
        """Latch a wall-contact event for any behavior task to observe."""
        self.wall = True
        self.wall_event_count += 1
        self.wall_last_switch = switch_id
        self.wall_last_event = encoded_event

    def clear_wall_flag(self):
        """Acknowledge the sticky wall event without changing switch state."""
        self.wall = False

    def update_position(self, x_m, y_m, heading_rad, imu_heading_rad):
        self.x_m = x_m
        self.y_m = y_m
        self.heading_rad = heading_rad
        self.imu_heading_rad = imu_heading_rad
        self.gps_valid = True
        self.gps_error = None

    def request_task(self, task_name, waypoint_index=-1, task_args=None):
        """Latch a request, optionally carrying the task's start parameters."""
        if task_name not in self.TASK_NAMES:
            raise ValueError("Unknown GPS task: " + str(task_name))
        if task_args is not None and not isinstance(task_args, dict):
            raise TypeError("Task parameters must be a dictionary")
        if self.requested_task is not None or self.active_task is not None:
            return False

        self.request_sequence += 1
        self.requested_request_id = self.request_sequence
        self.requested_task = task_name
        self.requested_waypoint = waypoint_index
        self.requested_args = (dict(task_args) if task_args is not None else {})
        setattr(self, "go_" + task_name, True)
        self.last_task_error = None
        return True

    def is_task_requested(self, task_name):
        return self.requested_task == task_name

    def get_requested_args(self, task_name):
        """Return parameters only when the named task owns the pending request."""
        if self.requested_task != task_name:
            return None
        return self.requested_args

    def begin_task(self, task_name):
        """Claim this task's request, or claim an idle system for manual use."""
        if task_name not in self.TASK_NAMES:
            raise ValueError("Unknown task: " + str(task_name))

        if self.active_task == task_name:
            return True
        if self.active_task is not None:
            return False
        if self.requested_task not in (None, task_name):
            return False

        self.active_args = self.requested_args
        if self.requested_task == task_name:
            self.active_waypoint = self.requested_waypoint
            self.active_request_id = self.requested_request_id
            self.last_started_waypoint = self.requested_waypoint
            self.last_started_request_id = self.requested_request_id
            self.requested_task = None
            self.requested_waypoint = -1
            self.requested_args = None
            self.requested_request_id = 0
        else:
            self.active_waypoint = -1
            self.active_request_id = 0
        setattr(self, "go_" + task_name, False)
        self.active_task = task_name
        return True

    def complete_task(self, task_name):
        """Release ownership or cancel an unclaimed request."""
        if self.active_task == task_name:
            self.active_task = None
            self.active_args = None
            self.active_waypoint = -1
            self.active_request_id = 0
            self.last_completed_task = task_name
            return True

        if self.requested_task == task_name:
            self.last_cancelled_waypoint = self.requested_waypoint
            self.last_cancelled_request_id = self.requested_request_id
            self.requested_task = None
            self.requested_waypoint = -1
            self.requested_args = None
            self.requested_request_id = 0
            setattr(self, "go_" + task_name, False)
            return True
        return False

    def cancel_all_tasks(self):
        self.requested_task = None
        self.requested_waypoint = -1
        self.requested_args = None
        self.request_sequence = 0
        self.requested_request_id = 0
        self.active_task = None
        self.active_args = None
        self.active_waypoint = -1
        self.active_request_id = 0
        self.last_started_request_id = 0
        self.last_started_waypoint = -1
        self.last_cancelled_request_id = 0
        self.last_cancelled_waypoint = -1
        for task_name in self.TASK_NAMES:
            setattr(self, "go_" + task_name, False)
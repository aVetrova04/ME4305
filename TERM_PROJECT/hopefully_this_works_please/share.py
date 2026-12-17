"""Cooperative motion requests, map pose and latched bumper contact."""


class SharedData:
    TASK_NAMES = ("imu", "straight", "turn")

    def __init__(self):
        self.x_m = 0.0
        self.y_m = 0.0
        self.heading_rad = 0.0
        self.imu_heading_rad = 0.0
        self.gps_valid = False
        self.wall = False
        self.wall_pressed = False
        self.requested_task = None
        self.requested_args = None
        self.active_task = None
        self.last_started_task = None

    def update_position(self, x_m, y_m, heading_rad, imu_heading_rad):
        self.x_m = x_m
        self.y_m = y_m
        self.heading_rad = heading_rad
        self.imu_heading_rad = imu_heading_rad
        self.gps_valid = True

    def request_task(self, task_name, args):
        if task_name not in self.TASK_NAMES:
            raise ValueError("Unknown motion task")
        if self.requested_task is not None or self.active_task is not None:
            return False
        self.last_started_task = None
        self.requested_task = task_name
        self.requested_args = args
        return True

    def is_task_requested(self, task_name):
        return self.requested_task == task_name

    def get_requested_args(self, task_name):
        if self.requested_task == task_name:
            return self.requested_args
        return None

    def begin_task(self, task_name):
        if self.active_task is not None or self.requested_task not in (None, task_name):
            return False
        self.active_task = task_name
        self.last_started_task = task_name
        self.requested_task = None
        self.requested_args = None
        return True

    def complete_task(self, task_name):
        if self.active_task == task_name:
            self.active_task = None
        if self.requested_task == task_name:
            self.requested_task = None
            self.requested_args = None

from pyb import Pin, Timer, USB_VCP, I2C
import gc

from MotorDriver import MotorDriver
from EncoderDriver import EncoderDriver
from observer import Observer, OBSERVER_PERIOD_MS, verify_design
# Board project dependency used by the Lab09 startup diagnostics.
from TERM_PROJECT.misc.pi_check import verify_pi
from taskmotor import MotorData, TaskMotor, MOTOR_PERIOD_MS, TICKS_PER_WHEEL_REVOLUTION
from taskbaseline import Lab09UI
from IMU_calibration import initialize_imu
from line_sensor import LineSensor, CHANNELS
from line_calibration import load_calibration
from taskline import TaskLine
from taskIMU import TaskIMU
from GPS import GPS, GPS_PERIOD_MS
from taskstraight import TaskStraight
from taskturn import TaskTurn
from taskwall import TaskWall, WallEventQueue
from SwitchDriver import SwitchDriver
from share import SharedData
from course import Course
import cotask


# Waypoint tuple formats and trigger rules are documented in GPS.py.
# Straight args: distance_mm, allowable_error_mm, backwards.
# Turn args: desired_angle_deg. Bumpers use shared.wall.
# After loading the Lab09 motor configuration, g starts the waypoint test
# and r starts the course from CP0. The s command stops either run.
# (100, 800) start interpreted as (0, 0) --> offset
GPS_WAYPOINTS = (
    (0, 0, .010, "straight", 1,
     {"distance_mm": 300, "allowable_error_mm": 20, "backwards": True}),
)
# TODO: CHECKPOINT COORDINATES - NO CORRECTION, TURN ANGLE MAGNITUDE ONLY
# TODO: add custom line follow gains
# AT CP0 (100, 800) - CP1 - lane change: trigger task no args
# AT CP1 (1300, 600) - CP2 - turn (14.47deg) then straight (800.391mm)
# AT CP2 (2075, 800) - cage - turn (102.095deg + 14.47deg) then straight (333.631mm)
# AT within cage (2000, 475) - turn (77.905deg)
# straight (till wall) - straight (mm) -- DRIVE STRAIGHT TILL ISR [figure out]
# backup (till line) (1775, 475)- straight (backwards) (125mm)
# turn (90deg)
# UNTIL (1775,225) - straight (75mm)
# turn (90deg)
# straight (300mm)
# straight (backwards) (300mm)
# turn (90deg)
# straight (100mm)
# AT (1775, 100) - turn (90deg) then straight (475mm)
# AT (1300, 100) - line follow
# AT (1300, 100) - AGAIN AFTER CIRCLE - straight (200mm)
# AT (1100, 100) - line follow
# AT CP6 (200, 100) - CP7 - turn (116.57deg) then straight (447.214mm)
# AT CP7 (400, 500) - CP8 - turn (108.435deg) then straight (424.264mm)
# AT CP8 (100, 800) - NOMINAL (0, 0) - done: turn off.

# Ordered track plan: (checkpoint, map_xy_mm, ((action, details), ...)).
# For GPS handoffs, map coordinates become ((x - 100) / 1000, (y - 800) / 1000)
# in metres with the robot facing east at launch. Use visit order for shared
# positions such as CP4A and CP0/CP8.
# TaskTurn takes CCW (left) as positive and CW (right) as negative.
GPS_CHECKPOINTS = (
    ("CP0", (100, 800), (
        # TODO: Add base_speed, kp_line and max_correction for the lane change.
        ("imu", {"lane_direction": -1, "gps_handoff": True}),
    )),
    ("CP1", (1300, 600), (
        # GPS hands off from the lane change. East to northeast.
        ("turn", {"desired_angle_deg": 14.47}),
        ("straight", {"distance_mm": 800.391}),
    )),
    ("CP2", (2075, 800), (
        # Northeast to south-southwest. The plotted leg gives about -117.465 deg.
        ("turn", {"desired_angle_deg": -(102.095 + 14.47)}),
        ("straight", {"distance_mm": 333.631}),
    )),
    ("Cage", (2000, 475), (
        # Turn right to face west toward the wall.
        ("turn", {"desired_angle_deg": -77.905}),
        ("straight_until_wall", {}),
        ("back_to_line", {"distance_mm": 125, "backwards": True,
                          "target_map_mm": (1775, 475)}),
        # Backing east leaves the robot facing west. Turn left to face south.
        ("turn", {"desired_angle_deg": 90}),
        ("straight", {"distance_mm": 75, "target_map_mm": (1775, 225)}),
        # At the GPS push-line location, turn left from south to east.
        ("turn", {"desired_angle_deg": 90}),
        ("straight", {"distance_mm": 300}),
        ("straight", {"distance_mm": 300, "backwards": True}),
        # Reversing the push leaves the robot facing east. Turn right to exit south.
        ("turn", {"desired_angle_deg": -90}),
        ("straight", {"distance_mm": 100, "target_map_mm": (1775, 100)}),
    )),
    ("CP3", (1775, 100), (
        # South to west, toward the first CP4A visit.
        ("turn", {"desired_angle_deg": -90}),
        ("straight", {"distance_mm": 475}),
    )),
    ("CP4A", (1300, 100), (
        # Switch from straight to line follow on the first GPS arrival.
        # TODO: Add base_speed, kp_line and max_correction for the circle.
        ("line", {}),
    )),
    ("CP4B", (1100, 300), ()),
    ("CP4C", (1300, 500), ()),
    ("CP4D", (1500, 300), ()),
    ("CP4A", (1300, 100), (
        # GPS hands off from line follow after passing CP4B, CP4C and CP4D.
        ("straight", {"distance_mm": 200}),
    )),
    ("CP5", (1100, 100), (
        # GPS hands off from the gap crossing to line follow.
        # TODO: Add base_speed, kp_line and max_correction for the wavy line.
        ("line", {}),
    )),
    ("CP6", (200, 100), (
        # GPS hands off from line follow. West to northeast.
        ("turn", {"desired_angle_deg": -116.57}),
        ("straight", {"distance_mm": 447.214}),
    )),
    ("CP7", (400, 500), (
        # GPS legs imply a +71.565 deg heading change. The notes give
        # the supplementary interior angle of 108.435 deg.
        ("turn", {"desired_angle_deg": 71.565}),
        ("straight", {"distance_mm": 424.264}),
    )),
    ("CP8", (100, 800), (
        # The GPS arrival here is the return to CP0 after passing CP7.
        ("shutdown", {}),
    )),
)

# TODO: Tune the GPS gate radius and stopping tolerance on the physical track.
COURSE_CHECKPOINT_RADIUS_MM = 50
COURSE_STRAIGHT_ERROR_MM = 20
COURSE_HANDOFF_TIMEOUT_MS = 60_000
# TODO: Measure the maximum wall approach distance and set the approach speed
# with the installed bumper. The course requires both settings to start.
COURSE_WALL_MAX_DISTANCE_MM = None
COURSE_WALL_SPEED_RAD_S = None

# QTR outputs 3-10 in harness order. Verify against the pin-layout workbook.
LINE_SENSOR_PINS = (
    Pin.cpu.C2, Pin.cpu.C3, Pin.cpu.C4, Pin.cpu.A0,
    Pin.cpu.A1, Pin.cpu.A4, Pin.cpu.A6, Pin.cpu.A7,
)
LINE_PERIOD_MS = 20
IMU_TASK_PERIOD_MS = 20
STRAIGHT_TASK_PERIOD_MS = 20
TURN_TASK_PERIOD_MS = 20
# SwitchDriver needs two passes to debounce. Use at least 30 ms.
WALL_TASK_PERIOD_MS = 30
# TODO: Enter the verified GPIO identifiers for normally-open bumper switches.
WALL_SWITCH_PIN_IDS = ()

# 70 mm wheels; negative encoder counts are forward.
WHEEL_RADIUS_M = 0.035
FORWARD_ENCODER_SIGN = -1


class SystemData:
    def __init__(self):
        self.exit_requested = False


def _imu_status(status):
    print("IMU:", status)


def main():
    # Keep both motor drivers asleep while the IMU and calibration are checked.
    Pin(Pin.cpu.C6, Pin.OUT_PP, value=0)
    Pin(Pin.cpu.C7, Pin.OUT_PP, value=0)

    if MOTOR_PERIOD_MS != OBSERVER_PERIOD_MS:
        raise ValueError("Motor task period and observer design must match")
    verify_design(TICKS_PER_WHEEL_REVOLUTION)
    verify_pi()
    gc.collect()

    # BNO055 uses I2C(2): PB10=SCL, PB11=SDA.
    # TODO: Verify that both heading and yaw rate increase on a left turn.
    i2c = I2C(2, I2C.MASTER, baudrate=100_000)
    if 0x28 not in i2c.scan():
        raise OSError("BNO055 not found at I2C address 0x28 on PB10/PB11")
    imu = initialize_imu(i2c, status_callback=_imu_status)

    pwm_tim = Timer(2, freq=20_000)
    left_motor = MotorDriver(Pin.cpu.A15, Pin.cpu.C10, Pin.cpu.C6,
                             pwm_tim, 1, polarity=-1)
    right_motor = MotorDriver(Pin.cpu.B3, Pin.cpu.C11, Pin.cpu.C7,
                              pwm_tim, 2, polarity=-1)
    left_motor.set_effort(0)
    right_motor.set_effort(0)
    left_motor.disable()
    right_motor.disable()

    left_enc = EncoderDriver(1, Pin.cpu.A8, Pin.cpu.A9, polarity=1)
    right_enc = EncoderDriver(3, Pin.cpu.B4, Pin.cpu.B5, polarity=-1)
    left_data = MotorData()
    right_data = MotorData()
    system = SystemData()
    shared = SharedData()

    left_observer = Observer(left_enc, TICKS_PER_WHEEL_REVOLUTION)
    right_observer = Observer(right_enc, TICKS_PER_WHEEL_REVOLUTION)
    left_task = TaskMotor(left_motor, left_enc, left_data, None, left_observer)
    right_task = TaskMotor(right_motor, right_enc, right_data, None, right_observer)
    left_task.reset_run()
    right_task.reset_run()

    # TODO: Install the measured eight-channel calibration JSON on the board.
    line_cal = load_calibration("Lab09 FINAL SUBMISSION/line_calibration.json", CHANNELS, min_span=10)
    line_sensor = LineSensor(
        LINE_SENSOR_PINS, line_cal["black"], line_cal["white"]
    )
    line_task = TaskLine(line_sensor, left_data, right_data, line_cal,
                         shared=shared)
    imu_task = TaskIMU(imu, line_task, left_data, right_data, shared=shared)

    # Construct GPS after encoder reset so the current launch pose is (0, 0).
    gps_task = GPS(
        imu, left_enc, right_enc, shared,
        waypoints=GPS_WAYPOINTS,
        wheel_radius_m=WHEEL_RADIUS_M,
        ticks_per_wheel_revolution=TICKS_PER_WHEEL_REVOLUTION,
        forward_sign=FORWARD_ENCODER_SIGN,
    )
    gps_task.waypoints_enabled = False
    # Behaviors request velocity; TaskMotor owns the motor outputs.
    straight_task = TaskStraight(
        imu, left_enc, right_enc, left_data, right_data, gps_task, shared
    )
    turn_task = TaskTurn(imu, left_data, right_data, shared)

    # Normally-open bumpers pull low on contact and latch shared.wall.
    wall_pins = tuple(
        Pin(pin_id, Pin.IN, Pin.PULL_UP) for pin_id in WALL_SWITCH_PIN_IDS
    )
    wall_event_queue = WallEventQueue(capacity=16)
    wall_switch_driver = SwitchDriver(wall_event_queue, wall_pins)
    wall_task = TaskWall(wall_switch_driver, wall_event_queue, shared, wall_pins)
    course = Course(
        GPS_CHECKPOINTS, shared,
        {"line": line_task, "imu": imu_task, "straight": straight_task, "turn": turn_task},
        COURSE_CHECKPOINT_RADIUS_MM, COURSE_STRAIGHT_ERROR_MM,
        COURSE_HANDOFF_TIMEOUT_MS, COURSE_WALL_MAX_DISTANCE_MM, COURSE_WALL_SPEED_RAD_S,
    )

    def start_waypoints():
        if gps_task.waypoints_enabled or course.running:
            raise RuntimeError("GPS motion already running")
        gps_task.start()
        gps_task.waypoints_enabled = True

    def start_course():
        if gps_task.waypoints_enabled or course.running:
            raise RuntimeError("GPS motion already running")
        course.start(bool(wall_pins))
        try:
            gps_task.start()
        except Exception:
            course.stop("gps_start_error")
            raise

    def stop_waypoints():
        course.stop()
        if gps_task.waypoints_enabled:
            gps_task.waypoints_enabled = False
            straight_task.stop()
            turn_task.stop()
            imu_task.stop()
            line_task.stop()
            shared.cancel_all_tasks()

    user_task = Lab09UI(
        USB_VCP(), left_data, right_data, system,
        left_task, right_task,
        getattr(cotask.task_list, "profile", None),
        start_waypoints=start_waypoints, stop_waypoints=stop_waypoints,
        start_course=start_course,
    )

    def gps_and_course():
        samples = gps_task.taskgps_gen_fcn()
        while True:
            valid = next(samples)
            if course.running:
                try:
                    if course.update():
                        user_task.stop()
                        system.exit_requested = True
                        user_task.write("# LAB09 COURSE COMPLETE")
                except RuntimeError as error:
                    user_task.stop()
                    user_task.write("# LAB09 COURSE ERROR " + str(error))
            yield valid

    left_job = cotask.Task(
        left_task.taskmotor_gen_fcn(), name="Left_Motor",
        priority=5, period=MOTOR_PERIOD_MS, profile=True)
    right_job = cotask.Task(
        right_task.taskmotor_gen_fcn(), name="Right_Motor",
        priority=5, period=MOTOR_PERIOD_MS, profile=True)
    gps_job = cotask.Task(
        gps_and_course(), name="GPS",
        priority=4, period=GPS_PERIOD_MS, profile=True)
    line_job = cotask.Task(
        line_task.taskline_gen_fcn(), name="Line",
        priority=3, period=LINE_PERIOD_MS, profile=True)
    imu_job = cotask.Task(
        imu_task.taskimu_gen_fcn(), name="IMU_Behavior",
        priority=3, period=IMU_TASK_PERIOD_MS, profile=True)
    straight_job = cotask.Task(
        straight_task.taskstraight_gen_fcn(), name="Straight",
        priority=3, period=STRAIGHT_TASK_PERIOD_MS, profile=True)
    turn_job = cotask.Task(
        turn_task.taskturn_gen_fcn(), name="Turn",
        priority=3, period=TURN_TASK_PERIOD_MS, profile=True)
    wall_job = cotask.Task(
        wall_task.taskwall_gen_fcn(), name="Wall_ISR",
        priority=4, period=WALL_TASK_PERIOD_MS, profile=True)
    user_job = cotask.Task(
        user_task.taskuser_gen_fcn(), name="User",
        priority=1, period=10, profile=True)

    jobs = (left_job, right_job, gps_job, wall_job, line_job, imu_job,
            straight_job, turn_job, user_job)
    for job in jobs:
        cotask.task_list.append(job)
    reset_profile = tuple(getattr(job, "reset_profile", None) for job in jobs)

    try:
        while not system.exit_requested:
            cotask.task_list.pri_sched()

            # Keep GPS prints out of the scheduler loop to protect motor timing.
            if user_task.profile_start:
                # The user dispatch that prepared the trial has already ended.
                user_task.profile_start = False
                if all(reset_profile):
                    for reset in reset_profile:
                        reset()
                    user_task.profile_scope = "trial"
                else:
                    user_task.profile_scope = "cumulative"
            if user_task.state == "profile":
                # Both wheels are disabled; snapshot before sending sample rows.
                user_task.report_profile()
                user_task.state = "header"
    except KeyboardInterrupt:
        print("Stopped by Ctrl-C")
    finally:
        course.stop("shutdown")
        gps_task.stop()
        straight_task.stop("shutdown")
        turn_task.stop("shutdown")
        wall_task.stop()
        imu_task.stop("shutdown")
        line_task.stop("shutdown")
        left_task.stop()
        right_task.stop()


if __name__ == "__main__":
    main()

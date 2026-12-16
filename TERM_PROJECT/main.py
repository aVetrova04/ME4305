from pyb import Pin, Timer, USB_VCP, I2C
import gc

from MotorDriver import MotorDriver
from EncoderDriver import EncoderDriver
from observer import Observer, OBSERVER_PERIOD_MS, verify_design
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
import cotask


# Coordinates/radii are metres from the launch pose.  Waypoints may use:
# (x_m, y_m, trigger_radius_m, task_name)
# (x_m, y_m, trigger_radius_m, task_name, max_triggers)
# "wall" is a sensor event flag (shared.wall), NOT a GPS behavior request.
# (x_m, y_m, trigger_radius_m, task_name, max_triggers, task_args)
# A waypoint triggers only on outside->inside transitions.  For example, a
# max_triggers value of 2 allows two executions; a third entry is ignored.
# Straight args: {"distance_mm": 300, "allowable_error_mm": 20, "backwards": True}
# Turn task args: {"desired_angle_deg": 90}
# Example only (not enabled):
# (0.50, 0.00, 0.06, "straight", 2,
#  {"distance_mm": 300, "allowable_error_mm": 20, "backwards": True})
# (100, 800) start interpreted as (0, 0) --> offset
GPS_WAYPOINTS = (0, 0, .010, "straight", 1, {"distance_mm": 300, "allowable_error_mm": 20, "backwards": True})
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

# Eight analog channels are the ones used by the supplied line_sensor.py and
# line_calibration.json (printed sensor outputs 3 through 10).  This pin order
# follows the uploaded pin-layout workbook; verify against the actual harness.
LINE_SENSOR_PINS = (
    Pin.cpu.C2, Pin.cpu.C3, Pin.cpu.C4, Pin.cpu.A0,
    Pin.cpu.A1, Pin.cpu.A4, Pin.cpu.A6, Pin.cpu.A7,
)
LINE_PERIOD_MS = 20
IMU_TASK_PERIOD_MS = 20
STRAIGHT_TASK_PERIOD_MS = 20
TURN_TASK_PERIOD_MS = 20
# SwitchDriver debounces by waiting two scheduler passes before reenabling an
# interrupt.  Use >=30 ms as recommended by SwitchDriver.py.
WALL_TASK_PERIOD_MS = 30
# Add verified GPIO identifiers for the normally-open wall/bump switch(es).
# The supplied pin plan does not identify bumper GPIOs, so this stays empty
# rather than claiming an unverified expansion pin.  Example syntax after
# physically verifying a free pin: (Pin.cpu.PC12,)
WALL_SWITCH_PIN_IDS = ()

# taskIMU.py and the uploaded robot setup use a 70 mm nominal wheel diameter.
# Encoder forward counts are negative with the polarities in this main.py.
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

    # The uploaded pin-layout workbook assigns BNO055 I2C to I2C(2),
    # PB10=SCL and PB11=SDA. initialize_imu restores imu_calibration.json or
    # performs the documented first-time gyro/accelerometer calibration.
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

    # Keep the behavior tasks registered and polling while idle.  Line and
    # IMU requests expose their go flags for the Dictator handoff; Straight
    # and Turn accept their own GPS requests because each waypoint carries
    # the required distance/angle arguments.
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
    # GPS posts turn/straight requests plus their waypoint-specific arguments.
    # These tasks claim those requests and run closed-loop using MotorData
    # velocity_setpoints; the TaskMotor loops remain the only motor drivers.
    straight_task = TaskStraight(
        imu, left_enc, right_enc, left_data, right_data, gps_task, shared
    )
    turn_task = TaskTurn(imu, left_data, right_data, shared)

    # Hardware edge ISR + cooperative event consumer.  A pressed switch is
    # active-low (normally-open switch to GND) and latches shared.wall=True.
    wall_pins = tuple(
        Pin(pin_id, Pin.IN, Pin.PULL_UP) for pin_id in WALL_SWITCH_PIN_IDS
    )
    wall_event_queue = WallEventQueue(capacity=16)
    wall_switch_driver = SwitchDriver(wall_event_queue, wall_pins)
    wall_task = TaskWall(wall_switch_driver, wall_event_queue, shared, wall_pins)

    # Existing Lab 09 USB interface is retained for motor diagnostics.
    user_task = Lab09UI(
        USB_VCP(), left_data, right_data, system,
        left_task, right_task,
        getattr(cotask.task_list, "profile", None)
    )

    left_job = cotask.Task(
        left_task.taskmotor_gen_fcn(), name="Left_Motor",
        priority=5, period=MOTOR_PERIOD_MS, profile=True)
    right_job = cotask.Task(
        right_task.taskmotor_gen_fcn(), name="Right_Motor",
        priority=5, period=MOTOR_PERIOD_MS, profile=True)
    gps_job = cotask.Task(
        gps_task.taskgps_gen_fcn(), name="GPS",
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

            # GPS coordinates and pending go flags remain in SharedData; do
            # not print from the scheduler loop and disturb motor timing.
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
        gps_task.stop()
        straight_task.stop("shutdown")
        turn_task.stop("shutdown")
        # Wall is event-only; stop its edge interrupts during shutdown.
        wall_task.stop()
        imu_task.stop("shutdown")
        line_task.stop("shutdown")
        left_task.stop()
        right_task.stop()


if __name__ == "__main__":
    main()
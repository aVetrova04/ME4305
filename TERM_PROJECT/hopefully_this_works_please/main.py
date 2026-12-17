"""Run the Romi's GPS integration test after a Nucleo USER B1 press."""

from pyb import Pin, Timer, I2C, Switch, LED, delay
from time import ticks_add, ticks_diff, ticks_ms
import gc

from MotorDriver import MotorDriver
from EncoderDriver import EncoderDriver
from observer import Observer, OBSERVER_PERIOD_MS
from taskmotor import MotorData, TaskMotor, MOTOR_PERIOD_MS, TICKS_PER_WHEEL_REVOLUTION
from IMU_calibration import initialize_imu
from line_sensor import LineSensor, CHANNELS
from line_calibration import load_calibration
from taskline import TaskLine
from taskIMU import TaskIMU
from GPS import GPS, GPS_PERIOD_MS, MAP_ORIGIN_MM
from taskstraight import TaskStraight
from taskturn import TaskTurn
from taskwall import TaskWall, WallEventQueue
from SwitchDriver import SwitchDriver
from share import SharedData


# "route" tests the coordinate gates, straight, turn, line and PC12 recovery.
# "lane" tests the GPS-requested lane change on the existing two-line fixture.
GPS_TEST = "route"
MAP_Y_SIGN = 1                 # +1 when physical left from launch increases map Y
IMU_HEADING_SIGN = 1           # Confirm heading increases on physical CCW turns
IMU_YAW_RATE_SIGN = 1          # Confirm yaw rate is positive during a physical CCW turn
GATE_RADIUS_MM = 12
LINE_SETTINGS = {"base_speed": 2.5, "kp_line": 0.12, "max_correction": 1.2}
LINE_YAW_DAMPING = 0.35

START_X, START_Y = MAP_ORIGIN_MM
STRAIGHT_END_MM = (START_X + 80, START_Y)
LINE_END_MM = (START_X + 80, START_Y + MAP_Y_SIGN * 80)
GPS_TEST_ROUTES = {
    "route": (
        (START_X, START_Y, "straight", {
            "target_map_mm": STRAIGHT_END_MM, "allowable_error_mm": 8,
        }),
        (*STRAIGHT_END_MM, "turn", {"desired_angle_deg": 90}),
        (*STRAIGHT_END_MM, "line", dict(LINE_SETTINGS, until_mm=LINE_END_MM)),
        (*LINE_END_MM, "wall", {}),
    ),
    "lane": (
        (START_X, START_Y, "imu", dict(
            LINE_SETTINGS, base_speed=4.0, stop_on_acquire=True
        )),
    ),
}

# QTR outputs 3–10 in harness order. PC12 is the active-low bumper input.
LINE_SENSOR_PINS = (
    Pin.cpu.C2, Pin.cpu.C3, Pin.cpu.C4, Pin.cpu.A0,
    Pin.cpu.A1, Pin.cpu.A4, Pin.cpu.A6, Pin.cpu.A7,
)
WALL_SWITCH_PIN_IDS = (Pin.cpu.C12,)
WALL_TASK_PERIOD_MS = 30
STEERING_PERIOD_MS = 20
BUTTON_DEBOUNCE_MS = 30

# The Lab 09 PI test defaults, with lower motor voltage limits for this fixture.
MOTOR_KP = 2.0
MOTOR_KI = 0.027
MOTOR_LIMIT_V = 3.0
BATTERY_REFERENCE_V = 7.65


def wait_for_b1(button):
    """Require a fresh, debounced press and release before enabling motion."""
    for state in (False, True, False):
        stable_from = None
        while True:
            now = ticks_ms()
            if button.value() == state:
                if stable_from is None:
                    stable_from = now
                elif ticks_diff(now, stable_from) >= BUTTON_DEBOUNCE_MS:
                    break
            else:
                stable_from = None
            delay(5)


def _imu_status(status):
    print("IMU", status)


def main():
    Pin(Pin.cpu.C6, Pin.OUT_PP, value=0)
    Pin(Pin.cpu.C7, Pin.OUT_PP, value=0)
    if MOTOR_PERIOD_MS != OBSERVER_PERIOD_MS:
        raise ValueError("Motor task period and observer design must match")

    # Restore the board's profile or calibrate while the motors are asleep.
    i2c = I2C(2, I2C.MASTER, baudrate=100_000)
    if 0x28 not in i2c.scan():
        raise OSError("BNO055 not found at I2C address 0x28 on PB10/PB11")
    imu = initialize_imu(i2c, heading_sign=IMU_HEADING_SIGN,
                         yaw_rate_sign=IMU_YAW_RATE_SIGN,
                         status_callback=_imu_status)
    calibration = load_calibration("line_calibration.json", CHANNELS, min_span=10)
    sensor = LineSensor(LINE_SENSOR_PINS, calibration["black"], calibration["white"])

    pwm_timer = Timer(2, freq=20_000)
    left_motor = MotorDriver(Pin.cpu.A15, Pin.cpu.C10, Pin.cpu.C6,
                             pwm_timer, 1, polarity=-1)
    right_motor = MotorDriver(Pin.cpu.B3, Pin.cpu.C11, Pin.cpu.C7,
                              pwm_timer, 2, polarity=-1)
    left_encoder = EncoderDriver(1, Pin.cpu.A8, Pin.cpu.A9, polarity=1)
    right_encoder = EncoderDriver(3, Pin.cpu.B4, Pin.cpu.B5, polarity=-1)
    left_data = MotorData()
    right_data = MotorData()
    for motor, data in ((left_motor, left_data), (right_motor, right_data)):
        motor.battery_voltage = BATTERY_REFERENCE_V
        data.kp = MOTOR_KP
        data.ki = MOTOR_KI
        data.v_min = -MOTOR_LIMIT_V
        data.v_max = MOTOR_LIMIT_V
    left_motor_task = TaskMotor(
        left_motor, left_encoder, left_data, None,
        Observer(left_encoder, TICKS_PER_WHEEL_REVOLUTION),
    )
    right_motor_task = TaskMotor(
        right_motor, right_encoder, right_data, None,
        Observer(right_encoder, TICKS_PER_WHEEL_REVOLUTION),
    )

    shared = SharedData()
    gps = GPS(imu, left_encoder, right_encoder, shared,
              waypoints=GPS_TEST_ROUTES[GPS_TEST],
              ticks_per_wheel_revolution=TICKS_PER_WHEEL_REVOLUTION,
              map_y_sign=MAP_Y_SIGN, gate_radius_mm=GATE_RADIUS_MM)
    line = TaskLine(sensor, left_data, right_data, calibration, shared,
                    imu=imu, yaw_damping=LINE_YAW_DAMPING)
    lane = TaskIMU(imu, line, left_data, right_data, shared)
    straight = TaskStraight(imu, left_encoder, right_encoder,
                            left_data, right_data, gps, shared)
    turn = TaskTurn(imu, left_data, right_data, shared)
    behaviors = {"line": line, "imu": lane, "straight": straight, "turn": turn}

    bumper_pins = tuple(Pin(pin, Pin.IN, Pin.PULL_UP) for pin in WALL_SWITCH_PIN_IDS)
    bumper_events = WallEventQueue()
    switch_driver = SwitchDriver(bumper_events, bumper_pins)
    wall = TaskWall(switch_driver, bumper_events, shared, bumper_pins)
    wall_led = LED(1)

    left_steps = left_motor_task.taskmotor_gen_fcn()
    right_steps = right_motor_task.taskmotor_gen_fcn()
    jobs = (
        [MOTOR_PERIOD_MS, 0, left_steps],
        [MOTOR_PERIOD_MS, 0, right_steps],
        [WALL_TASK_PERIOD_MS, 0, wall.taskwall_gen_fcn()],
        [GPS_PERIOD_MS, 0, gps.taskgps_gen_fcn()],
        [STEERING_PERIOD_MS, 0, line.taskline_gen_fcn()],
        [STEERING_PERIOD_MS, 0, lane.taskimu_gen_fcn()],
        [STEERING_PERIOD_MS, 0, straight.taskstraight_gen_fcn()],
        [STEERING_PERIOD_MS, 0, turn.taskturn_gen_fcn()],
    )

    try:
        print("GPS test", GPS_TEST, "ready. Press and release blue USER B1.")
        if GPS_TEST == "route":
            print("When the green LED lights, press and release the PC12 bumper.")
        gc.collect()
        wait_for_b1(Switch())
        wall.update()
        next(left_steps)
        next(right_steps)
        gps.start(behaviors)

        now = ticks_ms()
        for job in jobs:
            job[1] = now
        wall_waiting = False
        while gps.running:
            for job in jobs:
                period, due, task = job
                now = ticks_ms()
                if ticks_diff(now, due) >= 0:
                    next_due = ticks_add(due, period)
                    job[1] = next_due if ticks_diff(next_due, now) > 0 else ticks_add(now, period)
                    next(task)
            if wall_waiting != (gps.action == "wall"):
                wall_waiting = not wall_waiting
                if wall_waiting:
                    wall_led.on()
                else:
                    wall_led.off()
            delay(1)
    except KeyboardInterrupt:
        print("GPS test interrupted")
    finally:
        left_motor_task.stop()
        right_motor_task.stop()
        gps.stop("shutdown")
        wall.stop()
        wall_led.off()

    for event, action, x_mm, y_mm in gps.events:
        print("%s %s at (%.1f, %.1f) mm" % (event, action, x_mm, y_mm))
    if gps.error:
        print("GPS test FAIL", gps.error)
    elif gps.completed:
        print("GPS test PASS", GPS_TEST)


if __name__ == "__main__":
    main()

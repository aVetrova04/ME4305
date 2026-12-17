"""Romi track firmware. Place the robot at CP0 facing increasing map X."""

from pyb import Pin, Timer, I2C, Switch, delay
from time import ticks_diff, ticks_ms

from cotask import Scheduler, Task
from GPS import GPS, GPS_PERIOD_MS, MAP_ORIGIN_MM
from observer import Observer
from share import SharedData
from taskIMU import TaskIMU
from taskmotor import (MotorData, TaskMotor, MOTOR_PERIOD_MS, MOTOR_PERIOD_US,
                       TICKS_PER_WHEEL_REVOLUTION)
from taskstraight import TaskStraight
from taskturn import TaskTurn


IMU_HEADING_SIGN = -1   # BNO055 Euler heading is CW-positive.
IMU_YAW_RATE_SIGN = 1
LINE_SENSOR_PINS = (
    Pin.cpu.C2, Pin.cpu.C3, Pin.cpu.C4, Pin.cpu.A0,
    Pin.cpu.A1, Pin.cpu.A4, Pin.cpu.A6, Pin.cpu.A7,
)
WALL_SWITCH_PIN = Pin.cpu.C12
BUTTON_DEBOUNCE_MS = 30
MOTOR_KP = 2.0
MOTOR_KI = 0.027
MOTOR_LIMIT_V = 3.0
BATTERY_REFERENCE_V = 7.65
LEFT_ENCODER_POLARITY = -1
RIGHT_ENCODER_POLARITY = 1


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


def _motor_hardware():
    from MotorDriver import MotorDriver
    from EncoderDriver import EncoderDriver

    # PB14 uses TIM15_CH1 and avoids the PA15 debug pull-up during reset.
    left_pwm_timer = Timer(15, freq=20_000)
    right_pwm_timer = Timer(2, freq=20_000)
    left_motor = MotorDriver(Pin.cpu.B14, Pin.cpu.C10, Pin.cpu.C6,
                             left_pwm_timer, 1, polarity=1)
    right_motor = MotorDriver(Pin.cpu.B3, Pin.cpu.C11, Pin.cpu.C7,
                              right_pwm_timer, 2, polarity=1)
    left_encoder = EncoderDriver(1, Pin.cpu.A8, Pin.cpu.A9,
                                 polarity=LEFT_ENCODER_POLARITY)
    right_encoder = EncoderDriver(3, Pin.cpu.B4, Pin.cpu.B5,
                                  polarity=RIGHT_ENCODER_POLARITY)
    left_motor.battery_voltage = BATTERY_REFERENCE_V
    right_motor.battery_voltage = BATTERY_REFERENCE_V
    return left_motor, right_motor, left_encoder, right_encoder


def main():
    from IMU_calibration import initialize_imu
    from line_calibration import load_calibration
    from line_sensor import LineSensor, CHANNELS
    from SwitchDriver import SwitchDriver
    from taskwall import TaskWall, WallEventQueue

    Pin(Pin.cpu.C6, Pin.OUT_PP, value=0)
    Pin(Pin.cpu.C7, Pin.OUT_PP, value=0)
    i2c = I2C(2, I2C.MASTER, baudrate=100_000)
    imu = initialize_imu(i2c, heading_sign=IMU_HEADING_SIGN, yaw_rate_sign=IMU_YAW_RATE_SIGN)
    calibration = load_calibration("line_calibration.json", CHANNELS, min_span=10)
    sensor = LineSensor(LINE_SENSOR_PINS, calibration["black"], calibration["white"])
    left, right, left_enc, right_enc = _motor_hardware()
    left_obs = Observer(left_enc, TICKS_PER_WHEEL_REVOLUTION)
    right_obs = Observer(right_enc, TICKS_PER_WHEEL_REVOLUTION)
    left_data, right_data = MotorData(MOTOR_KI), MotorData(MOTOR_KI)
    left_task = TaskMotor(left, left_enc, left_data, left_obs, MOTOR_KP, MOTOR_LIMIT_V)
    right_task = TaskMotor(right, right_enc, right_data, right_obs, MOTOR_KP, MOTOR_LIMIT_V)

    shared = SharedData()
    gps = GPS(imu, left_obs, right_obs, shared, (left_data, right_data))
    line = TaskIMU(gps, sensor, left_data, right_data, shared)
    straight = TaskStraight(gps, left_data, right_data, shared)
    turn = TaskTurn(gps, left_data, right_data, shared)
    behaviors = {"imu": line, "straight": straight, "turn": turn}
    steering_steps = {
        "imu": line.taskimu_gen_fcn(),
        "straight": straight.taskstraight_gen_fcn(),
        "turn": turn.taskturn_gen_fcn(),
    }

    pin = Pin(WALL_SWITCH_PIN, Pin.IN, Pin.PULL_UP)
    queue = WallEventQueue()
    wall = TaskWall(SwitchDriver(queue, (pin,)), queue, shared, pin)

    def poll_wall():
        wall.update()
        gps.service_contact()

    def steer():
        name = shared.active_task or shared.requested_task
        if name is not None:
            next(steering_steps[name])

    # Service wall contact every motor frame. IMU acquisition and the active
    # steering task occupy different frames, each at 20 ms.
    jobs = (
        Task(poll_wall, MOTOR_PERIOD_MS, 0, 800),
        Task(gps.update, GPS_PERIOD_MS, 1500, 4500),
        Task(steer, GPS_PERIOD_MS, MOTOR_PERIOD_US + 1500, 2800),
    )
    scheduler = Scheduler(left_task.velocity_control, right_task.velocity_control,
                          MOTOR_PERIOD_US, jobs)
    interrupted = False
    try:
        print("Launch at", MAP_ORIGIN_MM, "mm facing +X. Press and release USER B1.")
        wait_for_b1(Switch())
        wall.update()
        left_enc.update()
        right_enc.update()
        left_obs.reset()
        right_obs.reset()
        gps.start(behaviors)
        scheduler.run(gps)
    except KeyboardInterrupt:
        interrupted = True
    except Exception as exc:
        gps.error = str(exc)
    finally:
        left_task.stop()
        right_task.stop()
        gps.stop("shutdown")
        wall.stop()

    x, y = gps.get_coordinates()
    if gps.error:
        print("Course stopped at row %d: %s" % (gps.index + 1, gps.error))
    elif interrupted:
        print("Course interrupted")
    elif gps.completed:
        print("Course complete at (%.1f, %.1f) mm" % (1000 * x, 1000 * y))
    print("Motor pair max gap %.3f ms, max lateness %.3f ms, gaps over 11 ms %d" %
          (scheduler.max_motor_gap_us / 1000, scheduler.max_motor_late_us / 1000,
           scheduler.motor_gaps_over_11ms))


if __name__ == "__main__":
    main()

"""Run the Romi's GPS integration test after a Nucleo USER B1 press."""

from pyb import Pin, Timer, I2C, Switch, LED, delay
from time import ticks_add, ticks_diff, ticks_ms
import gc


def _boot_heap(stage):
    gc.collect()
    if hasattr(gc, "mem_free"):
        print("GPS boot", stage, "heap free", gc.mem_free())


# Compile the larger navigation modules before loading the other drivers.
_boot_heap("before taskstraight")
from taskstraight import TaskStraight
_boot_heap("before GPS")
from GPS import GPS, GPS_PERIOD_MS, MAP_ORIGIN_MM
_boot_heap("navigation loaded")


# "route" tests the coordinate gates, straight, turn, line and PC12 recovery.
# "lane" tests the GPS-requested lane change on the existing two-line fixture.
# "wheels" tests the two motors and encoders with the chassis raised.
GPS_TEST = "wheels"
MAP_Y_SIGN = 1                 # +1 when physical left from launch increases map Y
IMU_HEADING_SIGN = 1           # Confirm heading increases on physical CCW turns
IMU_YAW_RATE_SIGN = 1          # Confirm yaw rate is positive during a physical CCW turn
GATE_RADIUS_MM = 12
LINE_SETTINGS = {"base_speed": 2.5, "kp_line": 0.12, "max_correction": 1.2}
LINE_YAW_DAMPING = 0.35
LINE_LOSS_WARNING = "GPS test WARNING Line centroid undefined. Continuing with straight fallback."

START_X, START_Y = MAP_ORIGIN_MM
STRAIGHT_END_MM = (START_X + 80, START_Y)
LINE_END_MM = (START_X + 80, START_Y + MAP_Y_SIGN * 80)
GPS_TEST_ROUTES = {
    "route": (
        (START_X, START_Y, "straight", {
            "target_map_mm": STRAIGHT_END_MM, "allowable_error_mm": 10,
        }),
        STRAIGHT_END_MM + ("turn", {"desired_angle_deg": 90}),
        STRAIGHT_END_MM + ("line", dict(
            LINE_SETTINGS, until_mm=LINE_END_MM, line_loss_fallback_speed_rad_s=1.5
        )),
        LINE_END_MM + ("wall", {}),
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
WHEEL_CHECK_PULSE_MS = 600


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
    left_encoder = EncoderDriver(1, Pin.cpu.A8, Pin.cpu.A9, polarity=1)
    right_encoder = EncoderDriver(3, Pin.cpu.B4, Pin.cpu.B5, polarity=1)
    left_motor.battery_voltage = BATTERY_REFERENCE_V
    right_motor.battery_voltage = BATTERY_REFERENCE_V
    return left_motor, right_motor, left_encoder, right_encoder


def _check_raised_wheels(left_motor, right_motor, left_encoder, right_encoder):
    print("Wheel check ready. Raise both wheels, then press and release blue USER B1.")
    wait_for_b1(Switch())
    for name, motor in (("left", left_motor), ("right", right_motor)):
        left_encoder.zero()
        right_encoder.zero()
        print("Wheel check driving", name, "forward")
        try:
            motor.enable()
            applied = motor.set_voltage(-MOTOR_LIMIT_V)
            start = ticks_ms()
            while ticks_diff(ticks_ms(), start) < WHEEL_CHECK_PULSE_MS:
                delay(10)
                left_encoder.update()
                right_encoder.update()
        finally:
            motor.disable()
        print("Wheel check", name, "PWM command V", applied,
              "encoder ticks L/R", left_encoder.get_position(), right_encoder.get_position())
        delay(1000)
    print("Wheel check complete")


def _report_straight_failure(straight, gps):
    if straight.failure_wheel_data is None:
        return
    from math import degrees

    x, y = gps.get_coordinates()
    print("Straight pose (%.1f, %.1f) mm, target (%.1f, %.1f) mm" %
          (x * 1000, y * 1000, straight.target_gps_x_m * 1000,
           straight.target_gps_y_m * 1000))
    print("Straight progress %.1f mm, heading change %.1f deg" %
          (straight.progress_m * 1000, degrees(straight.previous_relative_heading_rad)))
    print("Straight encoder delta ticks L/R",
          straight.previous_left_ticks - straight.start_left_ticks,
          straight.previous_right_ticks - straight.start_right_ticks)
    print("Straight wheel data L/R: setpoint %.2f %.2f, measured %.2f %.2f, "
          "observer %.2f %.2f rad/s, PWM command %.2f %.2f V" % straight.failure_wheel_data)


def main():
    Pin(Pin.cpu.C6, Pin.OUT_PP, value=0)
    Pin(Pin.cpu.C7, Pin.OUT_PP, value=0)

    if GPS_TEST == "wheels":
        _check_raised_wheels(*_motor_hardware())
        return

    # Restore the board's profile or calibrate while the motors are asleep.
    _boot_heap("before IMU")
    from IMU_calibration import initialize_imu

    i2c = I2C(2, I2C.MASTER, baudrate=100_000)
    if 0x28 not in i2c.scan():
        raise OSError("BNO055 not found at I2C address 0x28 on PB10/PB11")
    imu = initialize_imu(i2c, heading_sign=IMU_HEADING_SIGN,
                         yaw_rate_sign=IMU_YAW_RATE_SIGN,
                         status_callback=_imu_status)
    _boot_heap("IMU ready")

    if GPS_TEST == "lane":
        from taskIMU import TaskIMU
        _boot_heap("lane loaded")

    from taskmotor import MotorData, TaskMotor, MOTOR_PERIOD_MS, TICKS_PER_WHEEL_REVOLUTION
    _boot_heap("motor task loaded")
    from taskturn import TaskTurn
    from observer import Observer, OBSERVER_PERIOD_MS
    _boot_heap("turn and observer loaded")

    from line_sensor import LineSensor, CHANNELS
    from line_calibration import load_calibration
    from taskline import TaskLine
    from taskwall import TaskWall, WallEventQueue
    from SwitchDriver import SwitchDriver
    from share import SharedData
    _boot_heap("drivers loaded")

    if MOTOR_PERIOD_MS != OBSERVER_PERIOD_MS:
        raise ValueError("Motor task period and observer design must match")
    calibration = load_calibration("line_calibration.json", CHANNELS, min_span=10)
    sensor = LineSensor(LINE_SENSOR_PINS, calibration["black"], calibration["white"])

    left_motor, right_motor, left_encoder, right_encoder = _motor_hardware()
    left_data = MotorData(allocate_capture=False)
    right_data = MotorData(allocate_capture=False)
    for data in (left_data, right_data):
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
    straight = TaskStraight(imu, left_encoder, right_encoder,
                            left_data, right_data, gps, shared)
    turn = TaskTurn(imu, left_data, right_data, shared)
    behaviors = {"line": line, "straight": straight, "turn": turn}

    bumper_pins = tuple(Pin(pin, Pin.IN, Pin.PULL_UP) for pin in WALL_SWITCH_PIN_IDS)
    bumper_events = WallEventQueue()
    switch_driver = SwitchDriver(bumper_events, bumper_pins)
    wall = TaskWall(switch_driver, bumper_events, shared, bumper_pins)
    wall_led = LED(1)

    left_steps = left_motor_task.taskmotor_gen_fcn()
    right_steps = right_motor_task.taskmotor_gen_fcn()
    jobs = [
        [MOTOR_PERIOD_MS, 0, left_steps],
        [MOTOR_PERIOD_MS, 0, right_steps],
        [WALL_TASK_PERIOD_MS, 0, wall.taskwall_gen_fcn()],
        [GPS_PERIOD_MS, 0, gps.taskgps_gen_fcn()],
        [STEERING_PERIOD_MS, 0, line.taskline_gen_fcn()],
    ]
    if GPS_TEST == "lane":
        lane = TaskIMU(imu, line, left_data, right_data, shared)
        behaviors["imu"] = lane
        jobs.append([STEERING_PERIOD_MS, 0, lane.taskimu_gen_fcn()])
    jobs.extend((
        [STEERING_PERIOD_MS, 0, straight.taskstraight_gen_fcn()],
        [STEERING_PERIOD_MS, 0, turn.taskturn_gen_fcn()],
    ))

    reported_line_warning = False
    try:
        _boot_heap("scheduler ready")
        print("GPS test", GPS_TEST, "ready. Press and release blue USER B1.")
        if GPS_TEST == "route":
            print("When the green LED lights, press and release the PC12 bumper.")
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
            if (gps.line_fallback_used and not reported_line_warning and
                    not left_motor_task.closed_loop_enabled and
                    not right_motor_task.closed_loop_enabled):
                print(LINE_LOSS_WARNING)
                reported_line_warning = True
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
        wall_led.off()

    if gps.line_fallback_used and not reported_line_warning:
        print(LINE_LOSS_WARNING)
    for event, action, x_mm, y_mm in gps.events:
        print("%s %s at (%.1f, %.1f) mm" % (event, action, x_mm, y_mm))
    if gps.error:
        print("GPS test FAIL", gps.error)
        _report_straight_failure(straight, gps)
    elif gps.completed and gps.line_fallback_used:
        print("GPS test COMPLETE", GPS_TEST, "(line fallback used)")
    elif gps.completed:
        print("GPS test PASS", GPS_TEST)


if __name__ == "__main__":
    main()

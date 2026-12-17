"""Run the Romi's GPS integration test after a Nucleo USER B1 press."""

from pyb import Pin, Timer, I2C, Switch, LED, delay
from time import ticks_add, ticks_diff, ticks_ms, ticks_us
import gc


# Use "lane" for the separate lane-change preset.
GPS_TEST = "imu_line"


def _boot_heap(stage):
    gc.collect()
    if hasattr(gc, "mem_free"):
        print("GPS boot", stage, "heap free", gc.mem_free())


# Compile behavior modules before the IMU and motor objects occupy the heap.
if GPS_TEST in ("straight", "wall"):
    _boot_heap("before taskstraight")
    from taskstraight import TaskStraight
if GPS_TEST in ("turn", "wall"):
    _boot_heap("before taskturn")
    from taskturn import TaskTurn
    _boot_heap("taskturn loaded")
if GPS_TEST in ("line", "lane", "imu_line"):
    _boot_heap("before taskline")
    from taskline import TaskLine
if GPS_TEST in ("lane", "imu_line"):
    _boot_heap("before taskIMU")
    from taskIMU import TaskIMU
_boot_heap("before GPS")
from GPS import GPS, GPS_PERIOD_MS, MAP_ORIGIN_MM
_boot_heap("navigation loaded")


MAP_Y_SIGN = 1                 # +1 when physical left from launch increases map Y
IMU_HEADING_SIGN = -1          # Convert BNO055 clockwise Euler heading to CCW.
IMU_YAW_RATE_SIGN = 1          # Confirm yaw rate is positive during a physical CCW turn
GATE_RADIUS_MM = 12
LINE_SETTINGS = {"base_speed": 2.5, "kp_line": 0.12, "max_correction": 1.2}
LINE_YAW_DAMPING = 0.35
IMU_LINE_START_MM = (1100, 100)
IMU_LINE_TARGET_MM = (200, 100)
IMU_LINE_RADIUS_MM = 10
IMU_LINE_TIMEOUT_MS = 55_000
IMU_LINE_MOTOR_KP = 2.0
IMU_LINE_MOTOR_KI = 0.018
IMU_LINE_CRUISE_RAD_S = 8
IMU_LINE_WHEEL_SLEW_RAD_S2 = 6.0
IMU_LINE_GPS_PERIOD_MS = 40
IMU_LINE_HEADING_RAD = 3.141592653589793  # Launch facing decreasing map X.
START_X, START_Y = MAP_ORIGIN_MM
TRAVEL_TARGET_MM = (START_X + 80, START_Y)
TURN_TEST_ANGLES_DEG = (15, -15, 45, -45, 90, -90)
TURN_TEST_ANGLE_DEG = None     # Set one angle for a single turn. Positive is CW.
TURN_TEST_SIGN = -1            # Convert test input (CW positive) to CCW-positive heading.
GPS_TEST_ROUTES = {
    "straight": (
        (START_X, START_Y, "straight", {
            "target_map_mm": TRAVEL_TARGET_MM, "allowable_error_mm": 8,
        }),
    ),
    "line": (
        (START_X, START_Y, "line", dict(LINE_SETTINGS, until_mm=TRAVEL_TARGET_MM)),
    ),
    "imu_line": (
        IMU_LINE_START_MM + ("imu", dict(
            LINE_SETTINGS, base_speed=IMU_LINE_CRUISE_RAD_S, kp_line=-0.065,
            follow_only=True, until_mm=IMU_LINE_TARGET_MM,
            settled_radius_mm=IMU_LINE_RADIUS_MM,
        )),
    ),
    "turn": tuple((START_X, START_Y, "turn", {"desired_angle_deg": TURN_TEST_SIGN * angle})
                  for angle in (TURN_TEST_ANGLES_DEG if TURN_TEST_ANGLE_DEG is None
                                else (TURN_TEST_ANGLE_DEG,)) if angle != 0),
    "wall": ((START_X, START_Y, "wall", {}),),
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
LEFT_ENCODER_POLARITY = -1
RIGHT_ENCODER_POLARITY = 1
WHEEL_CHECK_PULSE_MS = 600
WHEEL_CHECK_MIN_TICKS = 20
WHEEL_CHECK_IDLE_TICKS = 10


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


def _check_imu_signs(imu):
    from math import degrees, pi

    print("IMU sign check. Press and release B1, then slowly turn the chassis left by hand.")
    wait_for_b1(Switch())
    start_heading = imu.heading_rad()
    start = ticks_ms()
    while ticks_diff(ticks_ms(), start) < 5000:
        heading_delta = (imu.heading_rad() - start_heading + pi) % (2 * pi) - pi
        print("IMU delta %.1f deg, yaw rate %.1f deg/s" %
              (degrees(heading_delta), degrees(imu.yaw_rate_rad_s())))
        delay(200)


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


def _check_raised_wheels(left_motor, right_motor, left_encoder, right_encoder):
    print("Wheel check ready. Raise both wheels, then press and release blue USER B1.")
    wait_for_b1(Switch())
    passed = True
    for index, (name, motor) in enumerate((("left", left_motor), ("right", right_motor))):
        for direction, sign in (("forward", -1), ("reverse", 1)):
            left_encoder.zero()
            right_encoder.zero()
            print("Wheel check driving", name, direction)
            try:
                motor.enable()
                applied = motor.set_voltage(sign * MOTOR_LIMIT_V)
                start = ticks_ms()
                while ticks_diff(ticks_ms(), start) < WHEEL_CHECK_PULSE_MS:
                    delay(10)
                    left_encoder.update()
                    right_encoder.update()
            finally:
                motor.disable()
            ticks = left_encoder.get_position(), right_encoder.get_position()
            print("Wheel check", name, direction, "PWM command V", applied,
                  "encoder ticks L/R", *ticks)
            if (sign * ticks[index] < WHEEL_CHECK_MIN_TICKS or
                    abs(ticks[1 - index]) > WHEEL_CHECK_IDLE_TICKS):
                print("Wheel check FAIL", name, direction,
                      "(driven encoder sign, drive motion, or idle encoder)")
                passed = False
            delay(1000)
    print("Wheel check encoder signs PASS" if passed else "Wheel check encoder signs FAIL")
    return passed


def _report_straight(straight, gps):
    wheel_data = straight.last_drive_wheel_data
    if wheel_data is None:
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
    print("Last straight drive sample L/R: setpoint %.2f %.2f, measured %.2f %.2f, "
          "observer %.2f %.2f rad/s, PWM command %.2f %.2f V" % wheel_data)
    if straight.gps_endpoint_error_mm is not None:
        print("Straight settled GPS error %.1f mm (limit %.1f mm)" %
              (straight.gps_endpoint_error_mm, straight.allowable_error_mm))


def _make_wall(shared):
    from taskwall import TaskWall, WallEventQueue
    from SwitchDriver import SwitchDriver

    pins = tuple(Pin(pin, Pin.IN, Pin.PULL_UP) for pin in WALL_SWITCH_PIN_IDS)
    queue = WallEventQueue()
    return TaskWall(SwitchDriver(queue, pins), queue, shared, pins)


def _make_line_sensor(robust=False):
    from line_sensor import LineSensor, CHANNELS
    from line_calibration import load_calibration

    calibration = load_calibration("line_calibration.json", CHANNELS, min_span=10)
    sensor = LineSensor(LINE_SENSOR_PINS, calibration["black"], calibration["white"])
    sensor.robust_centroid = robust
    return sensor, calibration


def _check_line_sensor():
    sensor, _ = _make_line_sensor(robust=True)
    print("QTR check. Press and release B1, then move tape from the robot's left across to its right.")
    wait_for_b1(Switch())
    deadline = ticks_add(ticks_ms(), 8000)
    while ticks_diff(deadline, ticks_ms()) > 0:
        centroid = sensor.update()
        print("QTR centroid mm", centroid, "weight", sensor.total_weight,
              "peak", sensor.peak_weight)
        delay(250)


def _check_wall_sensor(shared):
    wall = _make_wall(shared)
    try:
        print("PC12 sensor test. Release the bumper, then press and release B1.")
        wait_for_b1(Switch())
        wall.update()
        if shared.wall_pressed:
            print("Wall sensor FAIL bumper held at start")
            return
        wall.clear()
        count = shared.wall_event_count
        deadline = ticks_add(ticks_ms(), 30_000)
        for _ in range(2):
            print("Press and hold PC12 until PuTTY reports the press, then release.")
            saw_press = False
            while ticks_diff(deadline, ticks_ms()) > 0:
                wall.update()
                if wall.queue_overflow_seen or shared.wall_event_count > count + 1:
                    print("Wall sensor FAIL extra PC12 events")
                    return
                if (not saw_press and shared.wall_pressed and shared.wall
                        and shared.wall_last_switch == 12 and shared.wall_event_count == count + 1):
                    print("PC12 press: wall_pressed=1 wall=1 count=%d" % shared.wall_event_count)
                    saw_press = True
                if saw_press and not shared.wall_pressed:
                    if not shared.wall or shared.wall_event_count != count + 1:
                        print("Wall sensor FAIL contact did not stay latched")
                        return
                    print("PC12 release: wall_pressed=0 wall=1 count=%d" % shared.wall_event_count)
                    wall.clear()
                    print("PC12 acknowledged: wall=%d" % shared.wall)
                    count = shared.wall_event_count
                    break
                delay(WALL_TASK_PERIOD_MS)
            else:
                print("Wall sensor FAIL timed out waiting for PC12 press and release")
                return
        print("Wall sensor PASS")
    finally:
        wall.stop()


def main():
    Pin(Pin.cpu.C6, Pin.OUT_PP, value=0)
    Pin(Pin.cpu.C7, Pin.OUT_PP, value=0)

    if GPS_TEST == "wheels":
        _check_raised_wheels(*_motor_hardware())
        return
    if GPS_TEST == "imu_line_sensor":
        _check_line_sensor()
        return
    if GPS_TEST == "wall_sensor":
        from share import SharedData

        _check_wall_sensor(SharedData())
        return
    if GPS_TEST != "imu_signs" and GPS_TEST not in GPS_TEST_ROUTES:
        raise ValueError("Unknown GPS test " + GPS_TEST)
    if GPS_TEST == "turn" and not GPS_TEST_ROUTES["turn"]:
        raise ValueError("Turn test needs at least one nonzero angle")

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
    if GPS_TEST == "imu_signs":
        _check_imu_signs(imu)
        return

    from taskmotor import MotorData, TaskMotor, MOTOR_PERIOD_MS, TICKS_PER_WHEEL_REVOLUTION
    _boot_heap("motor task loaded")
    imu_line = GPS_TEST == "imu_line"
    if not imu_line:
        from observer import Observer, OBSERVER_PERIOD_MS

        if MOTOR_PERIOD_MS != OBSERVER_PERIOD_MS:
            raise ValueError("Motor task period and observer design must match")
    from share import SharedData
    _boot_heap("drivers loaded")

    left_motor, right_motor, left_encoder, right_encoder = _motor_hardware()
    left_observer = right_observer = None
    if not imu_line:
        left_observer = Observer(left_encoder, TICKS_PER_WHEEL_REVOLUTION)
        right_observer = Observer(right_encoder, TICKS_PER_WHEEL_REVOLUTION)
    left_data = MotorData(allocate_capture=False)
    right_data = MotorData(allocate_capture=False)
    for data in (left_data, right_data):
        data.kp = IMU_LINE_MOTOR_KP if imu_line else MOTOR_KP
        data.ki = IMU_LINE_MOTOR_KI if imu_line else MOTOR_KI
        if imu_line:
            data.velocity_slew_rad_s2 = IMU_LINE_WHEEL_SLEW_RAD_S2
        data.v_min = -MOTOR_LIMIT_V
        data.v_max = MOTOR_LIMIT_V
    left_motor_task = TaskMotor(
        left_motor, left_encoder, left_data, None,
        left_observer,
    )
    right_motor_task = TaskMotor(
        right_motor, right_encoder, right_data, None,
        right_observer,
    )

    shared = SharedData()
    gps = GPS(imu, left_encoder, right_encoder, shared,
              waypoints=GPS_TEST_ROUTES[GPS_TEST],
              ticks_per_wheel_revolution=TICKS_PER_WHEEL_REVOLUTION,
              map_y_sign=MAP_Y_SIGN, gate_radius_mm=GATE_RADIUS_MM,
              origin_mm=IMU_LINE_START_MM if imu_line else MAP_ORIGIN_MM,
              initial_heading_rad=IMU_LINE_HEADING_RAD if imu_line else 0.0,
              timeout_ms=IMU_LINE_TIMEOUT_MS if imu_line else 25_000,
              sample_line_yaw=imu_line,
              recover_on_bumper=GPS_TEST == "wall")
    behaviors = {}
    straight = None
    turn = None
    line = None
    turn_results = []
    job_max_us = [0] * 6 if imu_line else None

    wall = _make_wall(shared)
    wall_led = LED(1) if GPS_TEST == "wall" else None

    left_steps = left_motor_task.taskmotor_gen_fcn()
    right_steps = right_motor_task.taskmotor_gen_fcn()
    jobs = [
        [MOTOR_PERIOD_MS, 0, left_steps],
        [MOTOR_PERIOD_MS, 0, right_steps],
        [WALL_TASK_PERIOD_MS, 0, wall.taskwall_gen_fcn()],
        [IMU_LINE_GPS_PERIOD_MS if imu_line else GPS_PERIOD_MS, 0, gps.taskgps_gen_fcn()],
    ]
    try:
        if GPS_TEST in ("straight", "wall"):
            straight = TaskStraight(imu, left_encoder, right_encoder,
                                    left_data, right_data, gps, shared)
            behaviors["straight"] = straight
            jobs.append([STEERING_PERIOD_MS, 0, straight.taskstraight_gen_fcn()])
        if GPS_TEST in ("turn", "wall"):
            turn = TaskTurn(imu, left_data, right_data, shared)
            behaviors["turn"] = turn
            jobs.append([STEERING_PERIOD_MS, 0, turn.taskturn_gen_fcn()])
        if GPS_TEST in ("line", "lane", "imu_line"):
            sensor, calibration = _make_line_sensor(robust=imu_line)
            line = TaskLine(sensor, left_data, right_data, calibration, shared,
                            imu=gps if imu_line else imu,
                            yaw_damping=0.20 if imu_line else LINE_YAW_DAMPING)
            # TaskIMU starts this same line task while following either tape.
            jobs.append([STEERING_PERIOD_MS, 0, line.taskline_gen_fcn()])
            if GPS_TEST == "line":
                behaviors["line"] = line
            else:
                lane = TaskIMU(imu, line, left_data, right_data, shared)
                behaviors["imu"] = lane
                jobs.append([STEERING_PERIOD_MS, 0, lane.taskimu_gen_fcn()])

        _boot_heap("scheduler ready")
        print("GPS test", GPS_TEST, "ready. Press and release blue USER B1.")
        if GPS_TEST == "straight":
            print("Launch at", MAP_ORIGIN_MM, "mm facing +X. Target", TRAVEL_TARGET_MM, "mm.")
        elif GPS_TEST == "turn":
            print("Relative turns in degrees (positive CW):",
                  tuple(TURN_TEST_SIGN * row[3]["desired_angle_deg"]
                        for row in GPS_TEST_ROUTES["turn"]))
        elif imu_line:
            print("Center QTR over the tape at", IMU_LINE_START_MM,
                  "facing -X toward", IMU_LINE_TARGET_MM, "mm.")
            print("Line wheel PI Kp %.2f Ki %.3f, time limit %d s" %
                  (IMU_LINE_MOTOR_KP, IMU_LINE_MOTOR_KI, IMU_LINE_TIMEOUT_MS // 1000))
            print("Line wheel setpoint slew %.1f rad/s^2" % IMU_LINE_WHEEL_SLEW_RAD_S2)
            print("Line cruise %.2f rad/s, elapsed-time filtered encoder feedback" %
                  IMU_LINE_CRUISE_RAD_S)
        if wall_led is not None:
            print("When the green LED lights, press and release the PC12 bumper.")
        wait_for_b1(Switch())
        if imu_line:
            delay(250)  # Allow the chassis to settle after the button press.
        wall.update()
        next(left_steps)
        next(right_steps)
        gps.start(behaviors)
        if imu_line:
            left_motor_task.start_timing()
            right_motor_task.start_timing()

        now = ticks_ms()
        for job in jobs:
            job[1] = now
        if imu_line:
            # Avoid making every periodic job due on the same motor tick.
            for index, offset in enumerate((0, 0, 8, 2, 5, 5)):
                jobs[index][1] = ticks_add(now, offset)
        while gps.running:
            ran_navigation = False
            for index, job in enumerate(jobs):
                period, due, task = job
                now = ticks_ms()
                if ticks_diff(now, due) >= 0:
                    next_due = ticks_add(due, period)
                    job[1] = next_due if ticks_diff(next_due, now) > 0 else ticks_add(now, period)
                    if imu_line and index >= 2:
                        started_us = ticks_us()
                        next(task)
                        duration_us = ticks_diff(ticks_us(), started_us)
                        job_max_us[index] = max(job_max_us[index], duration_us)
                        # Recheck both motor deadlines before running another
                        # sensor task that might block.
                        ran_navigation = True
                        break
                    next(task)
                    if not gps.running:
                        break
            if (GPS_TEST == "turn" and gps.action == "turn" and
                    gps.index == len(turn_results) and turn.completed):
                turn_results.append((turn.desired_angle_deg, turn.turn_progress_rad))
            if wall_led is not None:
                if gps.action == "wall":
                    wall_led.on()
                else:
                    wall_led.off()
            if not ran_navigation:
                delay(1)
    except KeyboardInterrupt:
        print("GPS test interrupted")
    finally:
        left_motor_task.stop()
        right_motor_task.stop()
        gps.stop("shutdown")
        wall.stop()
        if wall_led is not None:
            wall_led.off()

    for event, action, x_mm, y_mm in gps.events:
        print("%s %s at (%.1f, %.1f) mm" % (event, action, x_mm, y_mm))
    if straight is not None:
        _report_straight(straight, gps)
    if imu_line:
        from math import degrees, sqrt

        x, y = gps.get_coordinates()
        dx = x * 1000 - IMU_LINE_TARGET_MM[0]
        dy = y * 1000 - IMU_LINE_TARGET_MM[1]
        print("Line GPS endpoint (%.1f, %.1f) mm, error %.1f mm (limit %d mm)" %
              (x * 1000, y * 1000, sqrt(dx * dx + dy * dy), IMU_LINE_RADIUS_MM))
        if line is not None:
            print("Line reacquisitions", getattr(line, "reacquisitions", 0))
            print("Line driving time %.1f s" % (line.elapsed_ms / 1000))
            print("Line last QTR centroid mm", line.centroid_mm,
                  "peak", getattr(line.sensor, "peak_weight", None))
        print("Motor loop worst gap L/R %.1f / %.1f ms, gaps >=15 ms %d / %d" %
              (left_motor_task.max_gap_us / 1000, right_motor_task.max_gap_us / 1000,
               left_motor_task.gaps_at_least_15ms, right_motor_task.gaps_at_least_15ms))
        print("Task worst runtime ms motor L/R %.1f / %.1f, bumper/GPS/QTR/IMU %.1f / %.1f / %.1f / %.1f" %
              (left_motor_task.max_exec_us / 1000, right_motor_task.max_exec_us / 1000,
               job_max_us[2] / 1000, job_max_us[3] / 1000,
               job_max_us[4] / 1000, job_max_us[5] / 1000))
        if hasattr(gps, "line_travel_m"):
            print("Line travel %.1f mm, yaw IMU %+.1f deg, wheels %+.1f deg (140 mm track)" %
                  (gps.line_travel_m * 1000, degrees(gps.line_imu_yaw_rad),
                   degrees(gps.line_wheel_yaw_rad)))
            print("Line Y using wheel yaw only %.1f mm" % (gps.line_wheel_y_m * 1000))
    if GPS_TEST in ("turn", "wall"):
        from math import degrees

        if GPS_TEST == "wall" and turn.completed:
            turn_results.append((turn.desired_angle_deg, turn.turn_progress_rad))
        for requested, progress in turn_results:
            requested *= TURN_TEST_SIGN
            actual = TURN_TEST_SIGN * degrees(progress)
            print("Turn PASS target %+.1f deg, settled %+.2f deg, error %+.2f deg" %
                  (requested, actual, actual - requested))
        if turn.error:
            requested = TURN_TEST_SIGN * turn.desired_angle_deg
            actual = TURN_TEST_SIGN * degrees(turn.turn_progress_rad)
            print("Turn FAIL target %+.1f deg, last %+.2f deg, error %+.2f deg" %
                  (requested, actual, actual - requested))
    if gps.error:
        print("GPS test FAIL", gps.error)
    elif gps.completed:
        print("GPS test PASS", GPS_TEST)


if __name__ == "__main__":
    main()

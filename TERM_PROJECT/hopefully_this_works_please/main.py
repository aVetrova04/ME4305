"""Romi track firmware. Place the robot at CP0 facing increasing map X."""

import gc
import sys

from pyb import Pin, Timer, I2C, Switch, delay
from time import ticks_diff, ticks_ms

# Other modes are "full", "cp2", "cage" and "launch_to_cage".
TEST_SEGMENT = "cp4"

IMU_HEADING_SIGN = -1   # BNO055 Euler heading is CW-positive.
IMU_YAW_RATE_SIGN = 1
LINE_SENSOR_PINS = (
    Pin.cpu.C2, Pin.cpu.C3, Pin.cpu.C4, Pin.cpu.A0,
    Pin.cpu.A1, Pin.cpu.A4, Pin.cpu.A6, Pin.cpu.A7,
)
WALL_SWITCH_PIN = Pin.cpu.C12
BUTTON_DEBOUNCE_MS = 30
MOTION_UPDATE_TIMEOUT_MS = 150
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
    gc.collect()
    from MotorDriver import MotorDriver
    gc.collect()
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


def _attach_line(gps, left_data, right_data, shared, behaviors, steering_steps,
                 after_circle=False):
    gc.collect()
    if after_circle:
        from tasktape import TaskTape as LineTask
    else:
        from taskIMU import TaskIMU as LineTask
    gc.collect()
    from line_sensor import LineSensor, CHANNELS
    gc.collect()
    from line_calibration import load_calibration

    calibration = load_calibration("line_calibration.json", CHANNELS, min_span=10)
    sensor = LineSensor(LINE_SENSOR_PINS, calibration["black"], calibration["white"])
    line = LineTask(gps, sensor, left_data, right_data, shared)
    behaviors["imu"] = line
    steering_steps["imu"] = line.taskimu_gen_fcn()
    return line


def _attach_motion(gps, left_data, right_data, shared, behaviors, steering_steps):
    gc.collect()
    from taskstraight import TaskStraight
    gc.collect()
    from taskturn import TaskTurn

    straight = TaskStraight(gps, left_data, right_data, shared)
    turn = TaskTurn(gps, left_data, right_data, shared)
    behaviors.update(straight=straight, turn=turn)
    steering_steps.update(straight=straight.taskstraight_gen_fcn(), turn=turn.taskturn_gen_fcn())


def _phase_end(route, start):
    """Group consecutive tape rows or motion rows for staged imports."""
    uses_tape = route[start][0] == "imu"
    end = start + 1
    while end < len(route) and (route[end][0] == "imu") == uses_tape:
        end += 1
    return end


def main():
    cage_only = TEST_SEGMENT == "cage"
    cp2_only = TEST_SEGMENT == "cp2"
    launch_to_cage = TEST_SEGMENT == "launch_to_cage"
    if TEST_SEGMENT not in ("cage", "cp2", "launch_to_cage", "cp4", "full"):
        raise ValueError("Unknown test segment")
    Pin(Pin.cpu.C6, Pin.OUT_PP, value=0)
    Pin(Pin.cpu.C7, Pin.OUT_PP, value=0)
    # Initialize before the navigation modules occupy heap. The live IMU
    # retains its driver, while the calibration helper can be reclaimed.
    gc.collect()
    import IMUDriver
    del IMUDriver
    gc.collect()
    from IMU_calibration import initialize_imu
    gc.collect()
    i2c = I2C(2, I2C.MASTER, baudrate=100_000)
    imu = initialize_imu(i2c, heading_sign=IMU_HEADING_SIGN, yaw_rate_sign=IMU_YAW_RATE_SIGN)
    del initialize_imu
    sys.modules.pop("IMU_calibration", None)
    gc.collect()
    from taskwall import TaskWall, WallEventQueue
    gc.collect()
    from SwitchDriver import SwitchDriver
    gc.collect()
    from GPS import (CAGE_TEST_WAYPOINTS, CP2, CP2_TEST_WAYPOINTS,
                     GPS, GPS_PERIOD_MS, LAUNCH_TO_CAGE_WAYPOINTS, MAP_ORIGIN_MM, TRACK_WAYPOINTS)
    gc.collect()
    from taskmotor import (MotorData, TaskMotor, MOTOR_PERIOD_MS, MOTOR_PERIOD_US,
                           TICKS_PER_WHEEL_REVOLUTION)
    gc.collect()
    if not cage_only:
        import taskIMU
        del taskIMU
        gc.collect()
        import line_sensor
        del line_sensor
        gc.collect()
        import line_calibration
        del line_calibration
        gc.collect()
    from cotask import Scheduler, Task
    gc.collect()
    from observer import Observer
    from share import SharedData
    left, right, left_enc, right_enc = _motor_hardware()
    left_obs = Observer(left_enc, TICKS_PER_WHEEL_REVOLUTION)
    right_obs = Observer(right_enc, TICKS_PER_WHEEL_REVOLUTION)
    left_data, right_data = MotorData(MOTOR_KI), MotorData(MOTOR_KI)
    left_task = TaskMotor(left, left_enc, left_data, left_obs, MOTOR_KP, MOTOR_LIMIT_V)
    right_task = TaskMotor(right, right_enc, right_data, right_obs, MOTOR_KP, MOTOR_LIMIT_V)

    shared = SharedData()
    if cage_only:
        route = CAGE_TEST_WAYPOINTS
    elif cp2_only:
        route = CP2_TEST_WAYPOINTS
    elif launch_to_cage:
        route = LAUNCH_TO_CAGE_WAYPOINTS
    else:
        route = TRACK_WAYPOINTS
    origin_mm = CP2 if cage_only else MAP_ORIGIN_MM
    phase_end = _phase_end(route, 0)
    uses_tape = route[0][0] == "imu"
    gps = GPS(imu, left_obs, right_obs, shared, (left_data, right_data),
              waypoints=route[:phase_end], origin_mm=origin_mm, recover_on_wall=not cp2_only,
              recover_unexpected_wall=False)
    line = None
    behaviors = {}
    steering_steps = {}
    if uses_tape:
        line = _attach_line(gps, left_data, right_data, shared, behaviors, steering_steps)
    else:
        _attach_motion(gps, left_data, right_data, shared, behaviors, steering_steps)

    pin = Pin(WALL_SWITCH_PIN, Pin.IN, Pin.PULL_UP)
    queue = WallEventQueue()
    wall = TaskWall(SwitchDriver(queue, (pin,)), queue, shared, pin)

    def poll_wall():
        wall.update()
        gps.service_contact()

    last_steer_ms = last_pose_ms = None

    def update_pose():
        nonlocal last_pose_ms
        gps.update()
        last_pose_ms = ticks_ms()

    def steer():
        nonlocal last_steer_ms
        name = shared.active_task or shared.requested_task
        if name is not None:
            next(steering_steps[name])
        last_steer_ms = ticks_ms()

    def drive_left():
        if left_data.velocity_setpoint or right_data.velocity_setpoint:
            now = ticks_ms()
            if last_steer_ms is None or ticks_diff(now, last_steer_ms) > MOTION_UPDATE_TIMEOUT_MS:
                raise RuntimeError("Steering update stalled while driving")
            if last_pose_ms is None or ticks_diff(now, last_pose_ms) > MOTION_UPDATE_TIMEOUT_MS:
                raise RuntimeError("GPS pose update stalled while driving")
        left_task.velocity_control()

    # Service wall contact every motor frame. IMU acquisition and the active
    # steering task occupy different frames, each at 20 ms.
    jobs = (
        Task(poll_wall, MOTOR_PERIOD_MS, 0, 800),
        Task(update_pose, GPS_PERIOD_MS, 1500, 4500),
        Task(steer, GPS_PERIOD_MS, MOTOR_PERIOD_US + 1500, 2800),
    )
    scheduler = Scheduler(drive_left, right_task.velocity_control,
                          MOTOR_PERIOD_US, jobs)
    interrupted = False
    after_circle = False
    start_ms = None
    free_before_run = None
    try:
        if cage_only:
            print("CP2 to cage wall recovery test")
        elif launch_to_cage:
            print("Launch through CP2 to cage wall recovery test")
        elif cp2_only:
            print("CP2 segment test")
        elif TEST_SEGMENT == "cp4":
            print("CP0 to CP4 approach test")
        else:
            print("Full course through cage, circle and CP8")
        print("Launch at", origin_mm, "mm facing +X. Press and release USER B1.")
        wait_for_b1(Switch())
        wall.update()
        left_enc.update()
        right_enc.update()
        left_obs.reset()
        right_obs.reset()
        gps.start(behaviors)
        gc.collect()
        free_before_run = gc.mem_free()
        start_ms = ticks_ms()
        scheduler.run(gps)
        while gps.completed:
            load_return = gps.index == len(route)
            if load_return and (TEST_SEGMENT != "full" or after_circle):
                break
            left_task.stop()
            right_task.stop()
            steering_steps.clear()
            behaviors.clear()
            if uses_tape:
                line = None
                old_modules = ("line_sensor", "line_calibration", "tasktape")
                if not after_circle:
                    old_modules += ("taskIMU",)
            else:
                old_modules = ("taskstraight", "taskturn")
            for name in old_modules:
                sys.modules.pop(name, None)
            if load_return:
                gc.collect()
                from course_return import RETURN_WAYPOINTS
                route += RETURN_WAYPOINTS
                after_circle = True
            uses_tape = route[gps.index][0] == "imu"
            phase_end = _phase_end(route, gps.index)
            if uses_tape:
                line = _attach_line(gps, left_data, right_data, shared, behaviors, steering_steps,
                                    after_circle=after_circle)
            else:
                _attach_motion(gps, left_data, right_data, shared, behaviors, steering_steps)
            wall.update()
            gps.continue_route(route[:phase_end])
            gc.collect()
            if gps.index == len(CP2_TEST_WAYPOINTS) and not cage_only:
                print("CP2 handoff. Free heap before cage", gc.mem_free())
            else:
                print("Route handoff before row %d. Free heap %d" % (gps.index + 1, gc.mem_free()))
            last_steer_ms = last_pose_ms = None
            scheduler.run(gps)
    except KeyboardInterrupt:
        interrupted = True
    except Exception as exc:
        gps.error = exc
    finally:
        left_task.stop()
        right_task.stop()
        line_state = line.state if line is not None else None
        gps.stop("shutdown")
        wall.stop()

    free_at_stop = gc.mem_free()
    gc.collect()
    x, y = gps.get_coordinates()
    if gps.error is not None:
        behavior = route[gps.index][0] if gps.index < len(route) else "finish"
        print("Course stopped at row %d (%s), pose (%.1f, %.1f) mm" %
              (gps.index + 1, behavior, 1000 * x, 1000 * y))
        if isinstance(gps.error, Exception):
            print("Error type", type(gps.error).__name__)
            sys.print_exception(gps.error)
        else:
            print(gps.error)
    elif interrupted:
        print("Course interrupted at row %d, pose (%.1f, %.1f) mm" %
              (gps.index + 1, 1000 * x, 1000 * y))
    elif gps.completed:
        print("Course complete at (%.1f, %.1f) mm" % (1000 * x, 1000 * y))
    else:
        print("Course exited without a completion flag")
    if start_ms is not None and gps.wall_contact_m is not None:
        contact_x, contact_y = gps.wall_contact_m
        print("PC12 contact at (%.1f, %.1f) mm" % (1000 * contact_x, 1000 * contact_y))
        if gps.wall_backup_mm is not None:
            print("Wall backup %.1f mm" % gps.wall_backup_mm)
        if gps.wall_turn_deg is not None:
            print("Wall turn %.2f deg CCW" % gps.wall_turn_deg)
    if line is not None and not after_circle and (line_state == line.DEPART or line_state == line.TURN_BACK):
        phase = "departure" if line_state == line.DEPART else (
            "return scan" if line.return_scan else "target approach")
        print("Lane %s, lateral %.0f mm, heading %.1f deg, cleared launch tape %s" %
              (phase, 1000 * line.lane_lateral_m, line.lane_heading_rad * 57.29578,
               line.cleared_start_line))
        print("Lane QTR current / strongest approach peak %.2f / %.2f, confirmed samples %d" %
              (line.sensor.peak_weight, line.search_peak, line.target_count))
    if not after_circle and getattr(line, "lane_capture_m", None) is not None:
        print("Lane tape acquired at (%.1f, %.1f) mm" %
              (1000 * line.lane_capture_m[0], 1000 * line.lane_capture_m[1]))
    if start_ms is not None:
        print("Run %.1f s, free heap bytes before run / at stop / after GC %d / %d / %d" %
              (ticks_diff(ticks_ms(), start_ms) / 1000.0, free_before_run, free_at_stop, gc.mem_free()))
    print("Motor pair max gap %.3f ms, max lateness %.3f ms, gaps over 11 ms %d" %
          (scheduler.max_motor_gap_us / 1000, scheduler.max_motor_late_us / 1000,
           scheduler.motor_gaps_over_11ms))
    print("Urgent heap collections %d, longest %.3f ms" %
          (scheduler.urgent_collections, scheduler.max_urgent_gc_us / 1000))


if __name__ == "__main__":
    main()

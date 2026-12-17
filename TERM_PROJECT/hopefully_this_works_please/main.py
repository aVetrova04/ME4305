from pyb import Pin, Timer, USB_VCP, I2C, Switch, LED, delay
from time import ticks_us, ticks_add, ticks_diff
from array import array
import gc
import micropython
import sys

def _boot_stage(stage):
    # Collect compiler temporaries while boot.py still has both drivers asleep.
    gc.collect()
    if hasattr(gc, "mem_free"):
        print("# ROMI BOOT", stage, "free:", gc.mem_free())


# Fast and slow track caps, in wheel rad/s. Slow is selected at boot.
COURSE_SPEED_RAD_S = 16.0
SLOW_TRACK_SPEED_RAD_S = 10.0
TRACK_LAUNCH_RAD_S = 2.0
TRACK_RISE_PER_MOTOR_TICK = .18  # 18 rad/s/s at a 10 ms wheel period.
CP0_MAX_TAPE_OFFSET_MM = 8.0
# Name, line Kp, lane Kp, line trim limit, lane trim limit, tape Kd.
# The original track tune was proportional on tape, with no tape D gain.
STEERING_TUNES = (("gentle", .20, .16, 4.0, 3.5, .012),
                  ("balanced", .30, .22, 5.0, 4.0, .012),
                  ("Tested tunes", .60, .40, 10.0, 7.0, 0.0))
LINE_SETTINGS = {"base_speed": COURSE_SPEED_RAD_S,
                 "kp_line": STEERING_TUNES[0][1],
                 "max_correction": STEERING_TUNES[0][3]}
LANE_SETTINGS = {"base_speed": COURSE_SPEED_RAD_S,
                 "kp_line": STEERING_TUNES[0][2],
                 "max_correction": STEERING_TUNES[0][4], "lane_direction": -1,
                 "gps_handoff": True, "depart_distance_m": .30,
                 "turn_angle_deg": 50.0, "yaw_rate_rad_s": 2.0, "yaw_kp": 2.0}
LINE_WHEEL_KP = .30
LANE_WHEEL_KP = .28
# Track PI gain per 10 ms update. The motor task adds voltage feedforward.
WHEEL_KI = .010
BATTERY_REFERENCE_V = 7.65
COURSE_VOLTAGE_LIMIT_V = 6.0
BENCH_SPEED_RAD_S = 5.0
WHEEL_CHECK_US = 2_000_000
WHEEL_SAMPLE_US = 100_000
CP8_MAX_SPEED_RAD_S = 3.0
IMU_HEADING_SIGN = -1  # The recorded raw heading fell on a physical left turn.
IMU_YAW_RATE_SIGN = 1  # Check live with '?' before any floor test.

# Ordered track plan: (checkpoint, map_xy_mm, ((action, details), ...)).
# For GPS handoffs, map coordinates become ((x - 100) / 1000, (y - 800) / 1000)
# in metres with the robot facing east at launch. Use visit order for shared
# positions such as CP4A and CP0/CP8.
# TaskTurn takes CCW (left) as positive and CW (right) as negative.
# Turn: (degrees,). Straight: (mm, target or None, reverse, speed cap or None).
# Course expands each action into task arguments when that action starts.
def _checkpoint_plan(line=LINE_SETTINGS, lane=LANE_SETTINGS):
    return (
        ("CP0", (100, 800), (
            ("imu", lane),
        )),
        ("CP1", (1300, 600), (
            # Route above the corner post; the direct CP1–CP2 chord is too close.
            ("turn", (24.090,)),
            ("straight", (439.037, (1700.8, 779.2))),
            ("turn", (-20.908,)),
            ("straight", (374.778, (2075, 800))),
        )),
        ("CP2", (2075, 800), (
            # From the clearance leg to the garage point already in the route.
            ("turn", (-106.176,)),
            ("straight", (333.542, (2000, 475))),
        )),
        ("Cage", (2000, 475), (
            # Turn right to face west toward the wall.
            ("turn", (-77.005,)),
            ("straight_until_wall", ()),
            ("back_to_line", (125, (1775, 475), True)),
            # Backing east leaves the robot facing west. Turn left to face south.
            ("turn", (90,)),
            ("straight", (250, (1775, 225))),
            # At the GPS push-line location, turn left from south to east.
            ("turn", (90,)),
            ("straight", (300,)),
            ("straight", (300, None, True)),
            # Reversing the push leaves the robot facing east. Turn right to exit south.
            ("turn", (-90,)),
            ("straight", (100, (1775, 100))),
        )),
        ("CP3", (1775, 100), (
            # South to west, toward the first CP4A visit.
            ("turn", (-90,)),
            ("straight", (475,)),
        )),
        ("CP4A", (1300, 100), (
            # Switch from straight to line follow on the first GPS arrival.
            ("line", line),
        )),
        ("CP4B", (1100, 300), ()),
        ("CP4C", (1300, 500), ()),
        ("CP4D", (1500, 300), ()),
        ("CP4A", (1300, 100), (
            # GPS hands off from line follow after passing CP4B, CP4C and CP4D.
            ("straight", (200,)),
        )),
        ("CP5", (1100, 100), (
            # GPS hands off from the gap crossing to line follow.
            ("line", line),
        )),
        ("CP6", (200, 100), (
            # GPS hands off from line follow. West to northeast.
            ("turn", (-116.57,)),
            ("straight", (447.214, (400, 500))),
        )),
        ("CP7", (400, 500), (
            # Point the rear toward CP8 and use the existing straight-task taper.
            ("turn", (-108.435,)),
            ("straight", (424.264, (100, 800), True, CP8_MAX_SPEED_RAD_S)),
        )),
        ("CP8", (100, 800), (
            # The GPS arrival here is the return to CP0 after passing CP7.
            ("shutdown", ()),
        )),
    )

# TODO: Tune the GPS gate radius and stopping tolerance on the physical track.
COURSE_CHECKPOINT_RADIUS_MM = 50
COURSE_STRAIGHT_ERROR_MM = 20
COURSE_HANDOFF_TIMEOUT_MS = 60_000
# From the map's cage to wall line, with the bumper ahead of the axle.
# A fresh physical hit is still required. Confirm clearance and switches first.
COURSE_WALL_MAX_DISTANCE_MM = 300.0
COURSE_WALL_SPEED_RAD_S = 2.5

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
WALL_SWITCH_PIN_IDS = (Pin.cpu.C12, Pin.cpu.D2, Pin.cpu.B15)

# 70 mm wheels; negative encoder counts are forward.
WHEEL_RADIUS_M = 0.035
FORWARD_ENCODER_SIGN = -1


class SystemData:
    def __init__(self):
        self.exit_requested = False


def _imu_status(status):
    print("IMU:", status)


def _start_imu():
    # Keep the motors asleep before importing or setting up the IMU.
    Pin(Pin.cpu.C6, Pin.OUT_PP, value=0)
    Pin(Pin.cpu.C7, Pin.OUT_PP, value=0)
    _boot_stage("track-modes: IMU import")
    from IMU_calibration import initialize_imu

    # BNO055 uses I2C(2): PB10=SCL, PB11=SDA.
    Pin(Pin.cpu.A10, Pin.OUT_PP, value=1)
    delay(50)
    i2c = I2C(2, I2C.MASTER, baudrate=100_000)
    if 0x28 not in i2c.scan():
        raise OSError("BNO055 not found at I2C address 0x28 on PB10/PB11")
    imu = initialize_imu(i2c, status_callback=_imu_status)
    # Apply course signs after verifying the calibration metadata.
    imu.heading_sign = IMU_HEADING_SIGN
    imu.yaw_rate_sign = IMU_YAW_RATE_SIGN
    return imu


def _read_line_calibration(channels):
    from line_calibration import load_calibration
    return load_calibration("line_calibration.json", channels, min_span=10)


class TrackLoop:
    def __init__(self, system, jobs):
        self.system = system
        self.jobs = jobs
        size = len(jobs)
        self.due = array("L", [0] * size)
        self.runs = array("L", [0] * size)
        self.work = array("L", [0] * size)
        self.late = array("L", [0] * size)
        self.skipped = array("L", [0] * size)

    def start(self):
        # Prime the generators with the motors disabled, before polling USB
        # or accepting a start request. Trace the last task entered at boot.
        for name, gen, _ in self.jobs:
            print("# ROMI FIRST PASS", name)
            next(gen)
        epoch = ticks_us()
        for i, (_, _, period_us) in enumerate(self.jobs):
            self.due[i] = ticks_add(epoch, period_us)

    def poll(self):
        # Snapshot eligibility once so both wheel tasks share the same release.
        frame = ticks_us()
        jobs = self.jobs
        i = 0
        while i < len(jobs):
            due = self.due[i]
            late = ticks_diff(frame, due)
            if late >= 0:
                _, gen, period_us = jobs[i]
                start = ticks_us()
                missed = late // period_us
                drift = ticks_diff(start, due)
                self.due[i] = ticks_add(due, (missed + 1) * period_us)
                next(gen)
                self.runs[i] += 1
                self.work[i] = max(self.work[i], ticks_diff(ticks_us(), start))
                self.late[i] = max(self.late[i], drift)
                self.skipped[i] += missed
                if self.system.exit_requested:
                    return
            i += 1

    def profile(self):
        rows = ["Task          Period ms  Runs  Max work/late us  Skipped"]
        for i, (name, _, period_us) in enumerate(self.jobs):
            rows.append("%-13s %8d %6d %8d/%-8d %d" % (
                name, period_us // 1000, self.runs[i],
                self.work[i], self.late[i], self.skipped[i],
            ))
        return "\n".join(rows)


def main():
    # Keep tracebacks in main and the board scheduler. Project imports are
    # smaller without per-instruction line tables; named stages locate faults.
    level = micropython.opt_level()
    try:
        micropython.opt_level(3)
        _run(level)
    except MemoryError:
        gc.collect()
        print("# ROMI HEAP after allocation failure")
        micropython.mem_info()
        raise
    finally:
        micropython.opt_level(level)


def _run(level):
    imu = _start_imu()
    sys.modules.pop("IMU_calibration", None)
    _boot_stage("IMU ready / UI import")
    from taskbaseline import Lab09UI

    _boot_stage("straight import")
    from taskstraight import TaskStraight
    _boot_stage("lane import")
    from taskIMU import TaskIMU
    _boot_stage("course import")
    from course import Course
    from taskturn import TaskTurn
    _boot_stage("navigation imports")
    from share import SharedData
    from GPS import GPS, GPS_PERIOD_MS
    gc.collect()
    from taskmotor import MotorData, TaskMotor, MOTOR_PERIOD_MS, TICKS_PER_WHEEL_REVOLUTION
    from ClosedLoop import verify_pi
    from MotorDriver import MotorDriver
    from EncoderDriver import EncoderDriver
    _boot_stage("switch and tape imports")
    from taskwall import TaskWall, WallEventQueue
    from SwitchDriver import SwitchDriver
    from line_sensor import LineSensor, CHANNELS
    from taskline import TaskLine
    _boot_stage("tape calibration")
    line_cal = _read_line_calibration(CHANNELS)
    sys.modules.pop("line_calibration", None)
    micropython.opt_level(level)
    _boot_stage("imports complete")

    verify_pi()
    gc.collect()

    pwm_tim = Timer(2, freq=20_000)
    left_pwm_tim = Timer(15, freq=20_000)
    # Arina's behaviors use negative requests for physical forward.
    left_motor = MotorDriver(Pin.cpu.B14, Pin.cpu.C10, Pin.cpu.C6,
                             left_pwm_tim, 1, polarity=1)
    right_motor = MotorDriver(Pin.cpu.B3, Pin.cpu.C11, Pin.cpu.C7,
                              pwm_tim, 2, polarity=1)
    left_motor.set_effort(0)
    right_motor.set_effort(0)
    left_motor.disable()
    right_motor.disable()

    left_enc = EncoderDriver(1, Pin.cpu.A8, Pin.cpu.A9, polarity=-1)
    right_enc = EncoderDriver(3, Pin.cpu.B4, Pin.cpu.B5, polarity=1)
    left_data = MotorData()
    right_data = MotorData()
    system = SystemData()
    shared = SharedData()

    left_task = TaskMotor(left_motor, left_enc, left_data)
    right_task = TaskMotor(right_motor, right_enc, right_data)
    left_task.reset_run()
    right_task.reset_run()

    line_sensor = LineSensor(
        LINE_SENSOR_PINS, line_cal["black"], line_cal["white"]
    )
    line_task = TaskLine(line_sensor, left_data, right_data, line_cal,
                         shared=shared)
    line_task.kd_line = STEERING_TUNES[0][5]
    imu_task = TaskIMU(imu, line_task, left_data, right_data, shared=shared)

    # Construct GPS after encoder reset so the current launch pose is (0, 0).
    gps_task = GPS(
        imu, left_enc, right_enc, shared,
        wheel_radius_m=WHEEL_RADIUS_M,
        ticks_per_wheel_revolution=TICKS_PER_WHEEL_REVOLUTION,
        forward_sign=FORWARD_ENCODER_SIGN,
    )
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
    course_speed = SLOW_TRACK_SPEED_RAD_S
    tune_index = 0
    course_line = dict(LINE_SETTINGS)
    course_lane = dict(LANE_SETTINGS)
    course_line["base_speed"] = course_lane["base_speed"] = course_speed
    course = Course(
        _checkpoint_plan(course_line, course_lane), shared,
        {"line": line_task, "imu": imu_task, "straight": straight_task, "turn": turn_task},
        COURSE_CHECKPOINT_RADIUS_MM, COURSE_STRAIGHT_ERROR_MM,
        COURSE_HANDOFF_TIMEOUT_MS, COURSE_WALL_MAX_DISTANCE_MM, COURSE_WALL_SPEED_RAD_S,
        wall_task=wall_task,
    )
    bench_deadline = None
    wheel_check_deadline = None
    wheel_sample_at = None
    applied_kp = None
    drive_peak = 0.0

    def set_wheel_tune(kp):
        nonlocal applied_kp
        for task, data in ((left_task, left_data), (right_task, right_data)):
            data.kp = kp
            data.ki = WHEEL_KI
            data.v_min = -COURSE_VOLTAGE_LIMIT_V
            data.v_max = COURSE_VOLTAGE_LIMIT_V
            task.controller.set_ki(WHEEL_KI)
            task.motor.battery_voltage = BATTERY_REFERENCE_V
        applied_kp = kp

    def motion_active():
        return (course.running or
                bench_deadline is not None or wheel_check_deadline is not None
                or shared.active_task is not None
                or shared.requested_task is not None)

    def reset_pose():
        left_enc.update()
        right_enc.update()
        gps_task.start()

    def prepare_course():
        if motion_active():
            raise RuntimeError("Stop the current motion first")
        course.validate(bool(wall_pins))

    def select_track(fast):
        nonlocal course_speed
        course_speed = COURSE_SPEED_RAD_S if fast else SLOW_TRACK_SPEED_RAD_S
        course_line["base_speed"] = course_lane["base_speed"] = course_speed
        return course_speed

    def select_steering(index=None):
        nonlocal tune_index
        if index is not None:
            tune_index = index
        name, line_kp, lane_kp, line_trim, lane_trim, kd = STEERING_TUNES[tune_index]
        if index is not None:
            course_line["kp_line"], course_line["max_correction"] = line_kp, line_trim
            course_lane["kp_line"], course_lane["max_correction"] = lane_kp, lane_trim
            line_task.kd_line = kd
        return ("Tune: %s | line P %.2f trim %.1f | lane P %.2f trim %.1f | D %.3f | wheel cap %.0f rad/s" %
                (name, line_kp, line_trim, lane_kp, lane_trim, kd, course_speed))

    def start_course():
        prepare_course()
        if max(abs(left_data.measured_speed_rad_s), abs(right_data.measured_speed_rad_s)) > .5:
            raise RuntimeError("Place the robot at CP0 and wait for both wheels to stop")
        # After the placement countdown, check the actual tape before
        # releasing either wheel. Do not search for tape under power.
        centroid = line_sensor.update()
        if centroid is None:
            raise RuntimeError("CP0: no tape under QTR; center over start tape and press ?")
        if abs(centroid) > CP0_MAX_TAPE_OFFSET_MM:
            raise RuntimeError("CP0: tape %.1f mm off center; reposition and press ?" % centroid)
        set_wheel_tune(LANE_WHEEL_KP)
        reset_pose()  # Capture CP0 after the placement countdown, not on boot.
        course.start(bool(wall_pins))
        user_task.trace("Steering: %s", STEERING_TUNES[tune_index][0])
        user_task.trace("GPS.py: pose zeroed at CP0")
        user_task.trace("CP0 tape %.1f mm; wheel cap %.0f rad/s", centroid, course_speed)

    def stop_motion():
        nonlocal bench_deadline, drive_peak, wheel_check_deadline
        course.stop()
        drive_peak = 0.0
        bench_deadline = None
        wheel_check_deadline = None
        straight_task.stop()
        turn_task.stop()
        imu_task.stop()
        line_task.stop()
        shared.cancel_all_tasks()

    def start_bench(kind):
        nonlocal bench_deadline, wheel_check_deadline, wheel_sample_at
        if motion_active():
            raise RuntimeError("Stop the current motion first")
        if kind == "rev":
            set_wheel_tune(LINE_WHEEL_KP)
            return
        if kind == "wheels":
            if max(abs(left_data.measured_speed_rad_s), abs(right_data.measured_speed_rad_s)) > .5:
                raise RuntimeError("Wait for both wheels to stop")
            # Same PI as the f bench test, with no line or heading corrections.
            set_wheel_tune(LINE_WHEEL_KP)
            left_task.test_gap_s = right_task.test_gap_s = 0.0
            now = ticks_us()
            wheel_check_deadline = ticks_add(now, WHEEL_CHECK_US)
            wheel_sample_at = ticks_add(now, WHEEL_SAMPLE_US)
            for data in (left_data, right_data):
                data.run_deadline_us = wheel_check_deadline
                data.velocity_setpoint = -BENCH_SPEED_RAD_S
            user_task.write("Wheel test: -5 rad/s each, 2 s | encoder PI P=%.2f I=%.3f" %
                            (LINE_WHEEL_KP, WHEEL_KI))
            return
        reset_pose()
        set_wheel_tune(LANE_WHEEL_KP if kind == "imu" else LINE_WHEEL_KP)
        args = dict(course_lane if kind == "imu" else course_line)
        args["base_speed"] = BENCH_SPEED_RAD_S
        if not shared.request_task(kind, task_args=args):
            raise RuntimeError("Could not start bench motion")
        bench_deadline = ticks_add(ticks_us(), 8000000)

    def read_bench():
        centroid = line_sensor.update()
        return ("Ticks L/R: {} / {} | heading {:.1f} deg | yaw {:.1f} deg/s | "
                "line mm: {} | weight: {:.2f} | bumpers: {} | bump count: {}").format(
                    left_enc.get_total_position(), right_enc.get_total_position(),
                    imu.heading_deg(), imu.yaw_rate_deg_s(), centroid,
                    line_sensor.total_weight, tuple((pin.pin(), not pin.value()) for pin in wall_pins),
                    shared.wall_event_count)

    user_task = Lab09UI(
        USB_VCP(), left_data, right_data, system,
        left_task, right_task, None,
        stop_motion=stop_motion,
        start_course=start_course, prepare_course=prepare_course,
        select_track=select_track, select_steering=select_steering,
        motion_active=motion_active, start_bench=start_bench, read_bench=read_bench,
        button=Switch(), led=LED(1),
    )
    course.trace = user_task.trace

    def gps_and_course():
        nonlocal wheel_sample_at
        samples = gps_task.taskgps_gen_fcn()
        while True:
            valid = next(samples)
            if wheel_check_deadline is not None:
                now = ticks_us()
                if ticks_diff(now, wheel_check_deadline) >= 0:
                    user_task.stop()
                    user_task.write("Longest wheel interval L/R: %.2f / %.2f ms (target %d)" % (
                        left_task.test_gap_s * 1000, right_task.test_gap_s * 1000,
                        MOTOR_PERIOD_MS))
                    user_task.write("# LAB09 WHEEL TEST STOPPED")
                elif ticks_diff(now, wheel_sample_at) >= 0:
                    wheel_sample_at = ticks_add(now, WHEEL_SAMPLE_US)
                    user_task.write("Wheel L/R rad/s: %.1f %.1f | filt: %.1f %.1f | cmd V: %.2f %.2f" % (
                        left_data.measured_speed_rad_s, right_data.measured_speed_rad_s,
                        left_data.estimated_speed_rad_s, right_data.estimated_speed_rad_s,
                        left_data.limited_voltage_V, right_data.limited_voltage_V))
            if bench_deadline is not None and (not valid or
                    ticks_diff(ticks_us(), bench_deadline) >= 0 or not motion_active_or_pending()):
                user_task.stop()
                user_task.write("# LAB09 BENCH STOPPED")
            if course.running:
                try:
                    if course.update():
                        user_task.stop()
                        system.exit_requested = True
                        user_task.write("# LAB09 COURSE COMPLETE")
                    elif applied_kp != LINE_WHEEL_KP and course.index > 0:
                        set_wheel_tune(LINE_WHEEL_KP)
                except RuntimeError as error:
                    user_task.stop()
                    user_task.write("# LAB09 COURSE ERROR " + str(error))
            yield valid

    def motion_active_or_pending():
        return shared.active_task is not None or shared.requested_task is not None

    def left_wheel_with_track_limit():
        nonlocal drive_peak
        motor = left_task.taskmotor_gen_fcn()
        while True:
            if course.running:
                left = left_data.velocity_setpoint
                right = right_data.velocity_setpoint
                peak = max(abs(left), abs(right))
                # Scale both together so steering stays proportional.
                # Reduction, including a lost-line stop, takes effect immediately.
                allowed = min(course_speed, max(TRACK_LAUNCH_RAD_S,
                                               drive_peak + TRACK_RISE_PER_MOTOR_TICK))
                if peak > allowed:
                    scale = allowed / peak
                    left *= scale
                    right *= scale
                drive_peak = min(peak, allowed)
                left_data.course_setpoint = left
                right_data.course_setpoint = right
            else:
                drive_peak = 0.0
                left_data.course_setpoint = right_data.course_setpoint = None
            yield next(motor)

    scheduler = TrackLoop(system, (
        ("Left_Motor", left_wheel_with_track_limit(), MOTOR_PERIOD_MS * 1000),
        ("Right_Motor", right_task.taskmotor_gen_fcn(), MOTOR_PERIOD_MS * 1000),
        ("GPS", gps_and_course(), GPS_PERIOD_MS * 1000),
        ("Wall_ISR", wall_task.taskwall_gen_fcn(), WALL_TASK_PERIOD_MS * 1000),
        ("Line", line_task.taskline_gen_fcn(), LINE_PERIOD_MS * 1000),
        ("IMU_Behavior", imu_task.taskimu_gen_fcn(), IMU_TASK_PERIOD_MS * 1000),
        ("Straight", straight_task.taskstraight_gen_fcn(), STRAIGHT_TASK_PERIOD_MS * 1000),
        ("Turn", turn_task.taskturn_gen_fcn(), TURN_TASK_PERIOD_MS * 1000),
        ("User", user_task.taskuser_gen_fcn(), 10000),
    ))
    user_task.scheduler_profile = scheduler.profile
    _boot_stage("scheduler ready")

    try:
        scheduler.start()
        print("# ROMI LOOP ACTIVE | inline | encoder PI | USB CDC:", user_task.vcp.isconnected(), "| h help | s stop")
        while not system.exit_requested:
            scheduler.poll()
    except KeyboardInterrupt:
        print("Stopped by Ctrl-C")
    finally:
        try:
            left_task.stop()
        finally:
            right_task.stop()
        course.stop("shutdown")
        gps_task.stop()
        straight_task.stop("shutdown")
        turn_task.stop("shutdown")
        wall_task.stop()
        imu_task.stop("shutdown")
        line_task.stop("shutdown")
        # The motors are off; send any queued exit message without waiting.
        for _ in range(16):
            if not user_task.flush():
                break


if __name__ == "__main__":
    main()

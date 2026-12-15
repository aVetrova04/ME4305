from pyb import Pin, Timer, USB_VCP
import gc
import queue

from MotorDriver import MotorDriver
from EncoderDriver import EncoderDriver
from SwitchDriver import SwitchDriver
from observer import Observer, OBSERVER_PERIOD_MS, verify_design
from pi_check import verify_pi
from taskmotor import MotorData, TaskMotor, MOTOR_PERIOD_MS, TICKS_PER_WHEEL_REVOLUTION
from taskbaseline import Lab09UI
import cotask


class SystemData:
    def __init__(self):
        self.exit_requested = False


def main():
    # Keep the drivers asleep through the one-step numerical check.
    Pin(Pin.cpu.C6, Pin.OUT_PP, value=0)
    Pin(Pin.cpu.C7, Pin.OUT_PP, value=0)
    if MOTOR_PERIOD_MS != OBSERVER_PERIOD_MS:
        raise ValueError("Motor task period and observer design must match")
    verify_design(TICKS_PER_WHEEL_REVOLUTION)
    verify_pi()
    gc.collect()

    pwm_tim = Timer(2, freq=20_000)
    left_motor = MotorDriver(Pin.cpu.A15, Pin.cpu.C10, Pin.cpu.C6,
                             pwm_tim, 1, polarity=-1)
    right_motor = MotorDriver(Pin.cpu.B3, Pin.cpu.C11, Pin.cpu.C7,
                              pwm_tim, 2, polarity=-1)
    left_motor.set_effort(0)
    right_motor.set_effort(0)
    left_motor.disable()
    right_motor.disable()

    # Same physical encoder pins as the supplied rewired checkpoint.
    front_q = queue.Queue()
    side_q = queue.Queue()
    front_switch = SwitchDriver(front_q, [])
    side_switch = SwitchDriver(side_q, [])

    left_enc = EncoderDriver(1, Pin.cpu.A8, Pin.cpu.A9, polarity=1)
    right_enc = EncoderDriver(3, Pin.cpu.B4, Pin.cpu.B5, polarity=-1)
    left_data = MotorData()
    right_data = MotorData()
    system = SystemData()
    left_observer = Observer(left_enc, TICKS_PER_WHEEL_REVOLUTION)
    right_observer = Observer(right_enc, TICKS_PER_WHEEL_REVOLUTION)
    left_task = TaskMotor(left_motor, left_enc, left_data, None, left_observer)
    right_task = TaskMotor(right_motor, right_enc, right_data, None, right_observer)
    left_task.reset_run()
    right_task.reset_run()

    # No line, IMU, or Dictator steering runs in this straight motor test.
    user_task = Lab09UI(USB_VCP(), left_data, right_data, system,
                        left_task, right_task, getattr(cotask.task_list, "profile", None))

    left_job = cotask.Task(
        left_task.taskmotor_gen_fcn(), name="Left_Motor",
        priority=5, period=MOTOR_PERIOD_MS, profile=True)
    right_job = cotask.Task(
        right_task.taskmotor_gen_fcn(), name="Right_Motor",
        priority=5, period=MOTOR_PERIOD_MS, profile=True)
    user_job = cotask.Task(
        user_task.taskuser_gen_fcn(), name="User",
        priority=1, period=10, profile=True)
    jobs = (left_job, right_job, user_job)
    for job in jobs:
        cotask.task_list.append(job)
    reset_profile = tuple(getattr(job, "reset_profile", None) for job in jobs)

    try:
        while not system.exit_requested:
            cotask.task_list.pri_sched()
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
        left_task.stop()
        right_task.stop()


if __name__ == "__main__":
    main()

"""10 ms closed-loop motor task for the track firmware."""
from time import ticks_us, ticks_diff
import math
from ClosedLoop import ClosedLoop

TICKS_PER_WHEEL_REVOLUTION = 1440
MOTOR_PERIOD_MS = 10
RAD_PER_TICK = 2 * math.pi / TICKS_PER_WHEEL_REVOLUTION
SPEED_FILTER_S = 0.030
# A fraction of the voltage predicted by the Lab 09 motor model (1/Km).
FEEDFORWARD_V_PER_RAD_S = 0.30


class MotorData:
    """Wheel commands and state shared with the behavior tasks."""

    def __init__(self):
        self.kp = 0.0
        self.ki = 0.0
        self.v_min = -3.0
        self.v_max = 3.0
        self.velocity_setpoint = 0.0
        self.course_setpoint = None  # Paired speed limit; None outside the course.
        self.measured_speed_rad_s = 0.0
        self.estimated_speed_rad_s = 0.0  # Filtered encoder speed; read by TaskStraight.
        self.limited_voltage_V = 0.0
        self.run_deadline_us = None


class TaskMotor:
    S_WAIT = 1

    def __init__(self, motor, encoder, shared, controller=None):
        self.motor = motor
        self.encoder = encoder
        self.shared = shared
        self.controller = controller if controller is not None else ClosedLoop()
        self.controller.set_kp(self.shared.kp)
        self.controller.set_ki(self.shared.ki)
        self.controller.set_lim(self.shared.v_min, self.shared.v_max)
        self.closed_loop_enabled = False
        self.drive_direction = 0
        self.test_gap_s = 0.0

    def reset_run(self):
        """Zero relative encoder position and reset the speed filter and PI."""

        self.encoder.zero()
        self.controller.reset()
        self.drive_direction = 0
        self.shared.measured_speed_rad_s = 0.0
        self.shared.estimated_speed_rad_s = 0.0

    def velocity_control(self):
        """Use filtered encoder speed to regulate the wheel at 10 ms."""

        now_us = ticks_us()
        deadline = self.shared.run_deadline_us
        if deadline is not None and ticks_diff(now_us, deadline) >= 0:
            # Stop even if the user task cannot service the USB link.
            self.stop()
            return

        # Use the actual sample interval so the filter keeps the same time
        # constant if a wheel update runs late.
        self.encoder.update()
        dt = self.encoder.dt
        measured = self.encoder.get_velocity() * RAD_PER_TICK
        filtered = self.shared.estimated_speed_rad_s
        if dt > 0:
            filtered += dt / (SPEED_FILTER_S + dt) * (measured - filtered)
            if deadline is not None and dt > self.test_gap_s:
                self.test_gap_s = dt
        self.shared.measured_speed_rad_s = measured
        self.shared.estimated_speed_rad_s = filtered

        requested = self.shared.course_setpoint
        if requested is None:
            requested = self.shared.velocity_setpoint
        if requested == 0:
            if self.closed_loop_enabled:
                self.motor.set_effort(0)
                self.motor.disable()
                self.closed_loop_enabled = False
                self.controller.reset()
                self.drive_direction = 0
            applied_voltage_V = 0.0
        else:
            # Reduce voltage when overspeeding, without commanding reverse
            # torque. A pivot or reverse move can still request either sign.
            direction = -1 if requested < 0 else 1
            if direction != self.drive_direction:
                self.controller.reset()
                self.drive_direction = direction
            lower = self.shared.v_min if direction < 0 else 0.0
            upper = self.shared.v_max if direction > 0 else 0.0
            bias = max(lower, min(requested * FEEDFORWARD_V_PER_RAD_S, upper))
            # Limit the PI term around the bias so anti-windup uses the
            # same limits as the total voltage applied to the motor.
            self.controller.set_kp(self.shared.kp)
            self.controller.set_lim(lower - bias, upper - bias)
            self.controller.set_vel(requested)
            voltage_V = max(lower, min(bias + self.controller.update(filtered), upper))
            if not self.closed_loop_enabled:
                self.motor.enable()
                self.closed_loop_enabled = True
            # Log the signed voltage after clipping and PWM rounding.
            applied_voltage_V = self.motor.set_voltage(voltage_V)
        self.shared.limited_voltage_V = applied_voltage_V

    def taskmotor_gen_fcn(self):
        self.stop()
        self.reset_run()
        yield self.S_WAIT
        while True:
            self.velocity_control()
            yield self.S_WAIT

    def stop(self):
        """Disable this motor and clear its setpoint."""
        self.motor.set_effort(0)
        self.motor.disable()
        self.closed_loop_enabled = False
        self.drive_direction = 0
        self.shared.velocity_setpoint = 0.0
        self.shared.course_setpoint = None
        self.shared.limited_voltage_V = 0.0
        self.shared.run_deadline_us = None
        self.controller.reset()

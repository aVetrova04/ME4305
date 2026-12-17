"""The paired 10 ms wheel velocity loops share one schedule."""

from time import ticks_us, ticks_diff
from math import pi
from ClosedLoop import ClosedLoop
from observer import OBSERVER_PERIOD_MS

TICKS_PER_WHEEL_REVOLUTION = 1440
MOTOR_PERIOD_MS = OBSERVER_PERIOD_MS
MOTOR_PERIOD_US = MOTOR_PERIOD_MS * 1000
RAD_PER_TICK = 2 * pi / TICKS_PER_WHEEL_REVOLUTION
ENCODER_FILTER_US = 45_000
LOW_SPEED_RAD_S = 0.8
OBSERVER_SPEED_RAD_S = 1.5


class MotorData:
    def __init__(self, ki):
        self.ki = ki
        self.velocity_setpoint = 0.0
        self.velocity_slew_rad_s2 = 0.0
        self.brake_at_zero = False
        self.drive_in_request_direction = False
        self.use_observer_feedback = True
        self.measured_speed_rad_s = 0.0
        self.estimated_speed_rad_s = 0.0
        self.limited_voltage_V = 0.0


class TaskMotor:
    def __init__(self, motor, encoder, data, observer, kp, voltage_limit):
        self.motor = motor
        self.encoder = encoder
        self.data = data
        self.observer = observer
        self.controller = ClosedLoop()
        self.controller.set_kp(kp)
        self.controller.set_ki(data.ki)
        self.voltage_limit = voltage_limit
        self.enabled = False
        self.ramped_setpoint = 0.0
        self.filtered_speed_rad_s = 0.0
        self.previous_us = None

    def velocity_control(self):
        now = ticks_us()
        dt_us = MOTOR_PERIOD_US
        if self.previous_us is not None:
            dt_us = max(1, ticks_diff(now, self.previous_us))
        self.previous_us = now

        encoder, data, controller = self.encoder, self.data, self.controller
        encoder.update()
        measured = encoder.get_velocity() * RAD_PER_TICK
        data.measured_speed_rad_s = measured
        filtered = self.filtered_speed_rad_s
        filtered += dt_us / (ENCODER_FILTER_US + dt_us) * (measured - filtered)
        self.filtered_speed_rad_s = filtered
        observer = self.observer
        position = observer.get_displacement_rad()
        if dt_us >= 2 * MOTOR_PERIOD_US:
            # A fixed-period model cannot catch up by replaying one encoder sample.
            observer.reset()
        estimate = observer.get_velocity_rad_s() if data.use_observer_feedback else filtered
        data.estimated_speed_rad_s = estimate

        requested = data.velocity_setpoint
        if requested == 0.0:
            self.ramped_setpoint = 0.0
            if self.enabled:
                self.motor.set_effort(0)
                if not data.brake_at_zero:
                    self.motor.disable()
                    self.enabled = False
            controller.reset()
            voltage = 0.0
        else:
            slew = data.velocity_slew_rad_s2
            if slew:
                previous = self.ramped_setpoint
                if previous * requested < 0:
                    previous = 0.0
                    controller.reset()
                step = slew * min(dt_us, 2 * MOTOR_PERIOD_US) / 1_000_000
                requested = previous + max(-step, min(step, requested - previous))
            self.ramped_setpoint = requested
            if controller.ki != data.ki:
                controller.set_ki(data.ki)
                controller.reset()
            v_max = self.voltage_limit
            v_min = -v_max
            if data.drive_in_request_direction:
                if requested < 0:
                    v_max = 0.0
                else:
                    v_min = 0.0
                if data.use_observer_feedback:
                    blend = (abs(requested) - LOW_SPEED_RAD_S) / (OBSERVER_SPEED_RAD_S - LOW_SPEED_RAD_S)
                    estimate = filtered + min(1.0, max(0.0, blend)) * (estimate - filtered)
            controller.set_lim(v_min, v_max)
            controller.set_vel(requested)
            if not self.enabled:
                self.motor.enable()
                self.enabled = True
            voltage = self.motor.set_voltage(controller.update(estimate))
        data.limited_voltage_V = voltage
        observer.update(voltage, position)

    def stop(self):
        self.motor.disable()
        self.enabled = False
        self.previous_us = None
        self.data.velocity_setpoint = 0.0
        self.data.limited_voltage_V = 0.0
        self.ramped_setpoint = 0.0
        self.controller.reset()

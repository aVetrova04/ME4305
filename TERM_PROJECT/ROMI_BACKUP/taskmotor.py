from time import ticks_us, ticks_diff, ticks_add
from array import array
import math
from ClosedLoop import ClosedLoop

TICKS_PER_WHEEL_REVOLUTION = 1440
MOTOR_PERIOD_MS = 10
ENCODER_FILTER_MS = 45
LOW_SPEED_RAD_S = 0.8
OBSERVER_SPEED_RAD_S = 1.5

class MotorData:
    """Shared request, status, and command data for one motor."""

    def __init__(self, allocate_capture=True):
        self.request = False
        self.busy = False
        self.ready = False

        self.cycle = 0

        # Shared closed-loop settings. Ki multiplies the per-sample error sum.
        self.kp = 0.0
        self.ki = 0.0
        self.v_min = -3.0
        self.v_max = 3.0

        # Storage for one 100-sample trial.
        self.time_us = None
        self.position = None
        self.velocity = None
        if allocate_capture:
            self._allocate_capture()

        # Requested wheel velocity, in rad/s.
        self.velocity_setpoint = 0.0
        self.velocity_slew_rad_s2 = 0.0   # Optional acceleration limit.
        self.brake_at_zero = False
        self.drive_in_request_direction = False
        # Current encoder-derived wheel velocity, in rad/s.
        self.measured_speed_rad_s = 0.0
        self.estimated_speed_rad_s = 0.0
        self.limited_voltage_V = 0.0
        self.capture_callback = None
        self.run_deadline_us = None

        self.count = 0
        self.effort = 0

    def _allocate_capture(self):
        time_us = array('L', (0 for _ in range(100)))
        position = array('l', (0 for _ in range(100)))
        velocity = array('f', (0 for _ in range(100)))
        self.time_us = time_us
        self.position = position
        self.velocity = velocity

    def clear(self):
        self.count = 0

    def add(self, time_us, position, velocity):
        if self.time_us is None:
            self._allocate_capture()
        index = self.count

        self.time_us[index] = time_us
        self.position[index] = position
        self.velocity[index] = velocity

        self.count = index + 1


class TaskMotor:

    S_INIT = 0
    S_WAIT = 1
    S_START_TRIAL = 2
    S_SAMPLE = 3
    S_WAIT_PRINT = 4
    S_PAUSE = 5
    S_FINISH = 6

    def __init__(self, motor, encoder, shared, controller, observer):
        self.motor = motor
        self.encoder = encoder
        self.shared = shared
        self.controller = controller if controller is not None else ClosedLoop()
        self.observer = observer
        self.controller.set_kp(self.shared.kp)
        self.controller.set_ki(self.shared.ki)
        self.controller.set_lim(self.shared.v_min, self.shared.v_max)

        # Step-response commands, in percent.
        self.efforts = []

        # Sample every 10 ms for 100 samples = approximately 1 second.
        self.sample_interval_us = 10_000
        self.samples_per_trial = 100

        self.state = self.S_INIT

        self.current_effort = 0
        self.sample_count = 0

        self.trial_start_us = 0
        self.next_sample_us = 0
        self.next_trial_us = 0
        self.closed_loop_enabled = False
        self.ramped_setpoint_rad_s = 0.0
        self.filtered_speed_rad_s = 0.0
        self.feedback_sample_us = None
        self.timing_active = False
        self.previous_start_us = None
        self.timing_samples = 0
        self.total_gap_us = 0
        self.max_gap_us = 0
        self.max_exec_us = 0
        self.gaps_over_11ms = 0
        self.gaps_at_least_15ms = 0

    def reset_run(self):
        """Zero the measured and estimated displacement at the same point."""

        self.encoder.zero()
        if self.observer is not None:
            self.observer.reset()
        self.controller.reset()
        self.shared.measured_speed_rad_s = 0.0
        self.shared.estimated_speed_rad_s = 0.0
        self.ramped_setpoint_rad_s = 0.0
        self.filtered_speed_rad_s = 0.0
        self.feedback_sample_us = None

    def start_timing(self):
        """Start fresh timing measurements for this trial."""

        self.previous_start_us = None
        self.timing_samples = 0
        self.total_gap_us = 0
        self.max_gap_us = 0
        self.max_exec_us = 0
        self.gaps_over_11ms = 0
        self.gaps_at_least_15ms = 0
        self.timing_active = True

    def record_timing(self, start_us):
        """Measure sample spacing and work done in the motor task."""

        execution_us = ticks_diff(ticks_us(), start_us)
        self.max_exec_us = max(self.max_exec_us, execution_us)
        if self.previous_start_us is not None:
            gap_us = ticks_diff(start_us, self.previous_start_us)
            self.total_gap_us += gap_us
            self.max_gap_us = max(self.max_gap_us, gap_us)
            if gap_us > 11000:
                self.gaps_over_11ms += 1
            if gap_us >= 15000:
                self.gaps_at_least_15ms += 1
        self.previous_start_us = start_us
        self.timing_samples += 1

    def timing_summary(self):
        """Report timing outside of the repeated control calculation."""

        mean_gap_us = 0
        if self.timing_samples > 1:
            mean_gap_us = self.total_gap_us / (self.timing_samples - 1)
        return {
            "samples": self.timing_samples,
            "mean_gap_us": mean_gap_us,
            "max_gap_us": self.max_gap_us,
            "max_exec_us": self.max_exec_us,
            "gaps_over_11ms": self.gaps_over_11ms,
            "gaps_at_least_15ms": self.gaps_at_least_15ms,
        }

    def velocity_control(self):
        """Update wheel feedback and apply a PI command."""

        now_us = ticks_us()
        deadline = self.shared.run_deadline_us
        if deadline is not None and ticks_diff(now_us, deadline) >= 0:
            # Stop even if the user task cannot service the USB link.
            self.stop()
            return

        # Update the encoder once. Read the estimate belonging to this tick.
        self.encoder.update()
        self.shared.measured_speed_rad_s = (
            self.encoder.get_velocity() * 2 * math.pi / TICKS_PER_WHEEL_REVOLUTION
        )
        dt_us = MOTOR_PERIOD_MS * 1000
        if self.feedback_sample_us is not None:
            dt_us = max(1, ticks_diff(now_us, self.feedback_sample_us))
        self.feedback_sample_us = now_us
        alpha = dt_us / (ENCODER_FILTER_MS * 1000 + dt_us)
        measured = self.shared.measured_speed_rad_s
        self.filtered_speed_rad_s += alpha * (measured - self.filtered_speed_rad_s)
        if self.observer is None:
            self.shared.estimated_speed_rad_s = self.filtered_speed_rad_s
        else:
            displacement_rad = self.observer.get_displacement_rad()
            self.shared.estimated_speed_rad_s = self.observer.get_velocity_rad_s()

        # Use the current estimate, then advance the observer after applying voltage.
        requested = self.shared.velocity_setpoint
        if requested == 0:
            self.ramped_setpoint_rad_s = 0.0
            if self.closed_loop_enabled:
                self.motor.set_effort(0)
                if not self.shared.brake_at_zero:
                    self.motor.disable()
                    self.closed_loop_enabled = False
            self.controller.reset()
            applied_voltage_V = 0.0
        else:
            slew = self.shared.velocity_slew_rad_s2
            if slew > 0.0:
                previous = self.ramped_setpoint_rad_s
                if previous * requested < 0.0:
                    previous = 0.0
                    self.controller.reset()
                # A missed deadline must not turn into a large setpoint jump.
                step = slew * min(dt_us, 2 * MOTOR_PERIOD_MS * 1000) / 1_000_000
                requested = previous + max(-step, min(step, requested - previous))
            self.ramped_setpoint_rad_s = requested
            self.controller.set_kp(self.shared.kp)
            v_min, v_max = self.shared.v_min, self.shared.v_max
            feedback = self.shared.estimated_speed_rad_s
            if self.shared.drive_in_request_direction:
                # Clamp in the PI so its anti-windup uses the applied limits.
                if requested < 0.0:
                    v_min, v_max = min(0.0, v_min), min(0.0, v_max)
                else:
                    v_min, v_max = max(0.0, v_min), max(0.0, v_max)
                if self.observer is not None:
                    blend = (abs(requested) - LOW_SPEED_RAD_S) / (OBSERVER_SPEED_RAD_S - LOW_SPEED_RAD_S)
                    blend = min(1.0, max(0.0, blend))
                    feedback = self.filtered_speed_rad_s + blend * (feedback - self.filtered_speed_rad_s)
            self.controller.set_lim(v_min, v_max)
            self.controller.set_vel(requested)
            voltage_V = self.controller.update(feedback)
            if not self.closed_loop_enabled:
                self.motor.enable()
                self.closed_loop_enabled = True
            # Log the signed voltage after clipping and PWM rounding.
            applied_voltage_V = self.motor.set_voltage(voltage_V)
        self.shared.limited_voltage_V = applied_voltage_V

        # Log the current estimate before updating it for the next tick.
        if self.shared.capture_callback is not None:
            self.shared.capture_callback(now_us, self.shared)
        if self.observer is not None:
            self.observer.update(applied_voltage_V, displacement_rad)

        if self.timing_active:
            self.record_timing(now_us)

    def taskmotor_gen_fcn(self):
        """Generator implementing the nonblocking motor state machine."""

        while True:
            if self.state == self.S_INIT:
                self.motor.set_effort(0)
                self.motor.disable()
                self.closed_loop_enabled = False
                self.reset_run()

                self.shared.request = False
                self.shared.busy = False
                self.shared.ready = False
                self.shared.clear()

                self.state = self.S_WAIT

            # Wait for a test request.
            elif self.state == self.S_WAIT:
                if self.shared.request:
                    self.motor.set_effort(0)
                    self.motor.disable()
                    self.closed_loop_enabled = False
                    self.shared.request = False
                    self.shared.busy = True
                    self.shared.ready = False
                    self.shared.clear()

                    self.efforts = [self.shared.cycle]

                    self.state = self.S_START_TRIAL

                else:
                    self.velocity_control()

            # Start the next step-response trial.
            elif self.state == self.S_START_TRIAL:

                if len(self.efforts) == 0:
                    self.state = self.S_FINISH

                else:
                    self.current_effort = self.efforts.pop(0)
                    self.sample_count = 0

                    self.shared.clear()
                    self.shared.effort = self.current_effort

                    # Reset encoder so each trial starts at zero.
                    self.encoder.zero()

                    self.motor.enable()
                    self.motor.set_effort(self.current_effort)

                    self.trial_start_us = ticks_us()
                    self.next_sample_us = self.trial_start_us

                    self.state = self.S_SAMPLE

            # Collect samples without blocking the scheduler.
            elif self.state == self.S_SAMPLE:
                now_us = ticks_us()

                if ticks_diff(now_us, self.next_sample_us) >= 0:
                    # Legacy PWM test measures the encoder without feedback.
                    self.encoder.update()

                    elapsed_us = ticks_diff(
                        now_us,
                        self.trial_start_us
                    )

                    self.shared.add(
                        elapsed_us,
                        self.encoder.get_position(),
                        self.encoder.get_velocity()
                    )

                    self.sample_count += 1

                    self.next_sample_us = ticks_add(
                        self.next_sample_us,
                        self.sample_interval_us
                    )

                    if self.sample_count >= self.samples_per_trial:
                        self.motor.set_effort(0)
                        self.motor.disable()

                        self.shared.ready = True

                        self.state = self.S_WAIT_PRINT

            elif self.state == self.S_WAIT_PRINT:
                if not self.shared.ready:

                    # Pause one second between trials.
                    self.next_trial_us = ticks_add(
                        ticks_us(),
                        1_000_000
                    )

                    self.state = self.S_PAUSE

            elif self.state == self.S_PAUSE:
                if ticks_diff(ticks_us(), self.next_trial_us) >= 0:
                    self.state = self.S_START_TRIAL

            # Leave ready clear so TaskUser cannot print another empty trial.
            elif self.state == self.S_FINISH:
                self.motor.set_effort(0)
                self.motor.disable()
                self.closed_loop_enabled = False

                self.shared.busy = False
                self.shared.ready = False
                self.shared.request = False
                self.shared.clear()

                # Open-loop diagnostics use a separate encoder reference.
                self.reset_run()
                self.state = self.S_WAIT

            else:
                raise ValueError("Invalid TaskMotor state")

            yield self.state

    def stop(self):
        """Safely disable this motor during shutdown."""

        self.motor.set_effort(0)
        self.motor.disable()
        self.closed_loop_enabled = False
        self.timing_active = False
        self.shared.velocity_setpoint = 0.0
        self.ramped_setpoint_rad_s = 0.0
        self.filtered_speed_rad_s = 0.0
        self.feedback_sample_us = None
        self.shared.brake_at_zero = False
        self.shared.drive_in_request_direction = False
        self.shared.limited_voltage_V = 0.0
        self.shared.capture_callback = None
        self.shared.run_deadline_us = None
        self.controller.reset()

        self.shared.request = False
        self.shared.busy = False
        self.shared.ready = False
        self.shared.clear()

        self.state = self.S_WAIT

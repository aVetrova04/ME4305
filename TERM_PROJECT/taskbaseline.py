"""Track console and blue-button start/stop."""
from time import ticks_us, ticks_diff, ticks_add

BUILD_ID = "romi-track-smooth"
COUNTDOWN_US = 3000000
BUTTON_DEBOUNCE_US = 30000
HELP = (
    b'# ROMI READY romi-track-smooth\r\n'
    b'Romi controls (upper or lower case)\r\n'
    b'Key  | Action                      | Key  | Action\r\n'
    b'-----+-----------------------------+------+-----------------------------\r\n'
    b'1    | Slow track (10 rad/s)       | 2    | Select fast track (16 rad/s)\r\n'
    b'3    | Gentle steering (default)   | 4    | Balanced steering\r\n'
    b'5    | Tested tunes                | t    | Show selected tune\r\n'
    b'd    | Wheel test (2 s, 5 rad/s)   | e    | Exit and stop\r\n'
    b'f    | Bench line follow           | h    | Help\r\n'
    b'm    | Bench lane change           | n    | Numeric checks\r\n'
    b'p    | Scheduler profile           |      |\r\n'
    b'r    | Course (3 s countdown)      | s    | Stop / cancel countdown\r\n'
    b'v    | Preview rev (wheels raised) | ?    | Encoder, IMU, tape, bumpers\r\n'
    b'Blue | Start / cancel / stop       |      |\r\n'
)


class Lab09UI:
    def __init__(self, vcp, left_data, right_data, system,
                 left_task, right_task, scheduler_profile,
                 stop_motion=None, start_course=None, prepare_course=None,
                 motion_active=None, start_bench=None, read_bench=None,
                 button=None, led=None, select_track=None, select_steering=None):
        self.vcp = vcp
        self.data = (left_data, right_data)
        self.tasks = (left_task, right_task)
        self.system = system
        self.scheduler_profile = scheduler_profile
        self.stop_motion = stop_motion
        self.start_course = start_course
        self.prepare_course = prepare_course
        self.select_track = select_track
        self.select_steering = select_steering
        self.motion_active = motion_active
        self.start_bench = start_bench
        self.read_bench = read_bench
        self.button = button
        self.led = led
        self.button_stable = self.button_raw = bool(button.value()) if button is not None else False
        self.button_changed_us = ticks_us()
        self.countdown_end = None
        self.last_countdown = None
        self.preview_stage = 0
        self.preview_end = None
        self.tx = b""
        self.sent = 0
        self.rx = bytearray(1)
        self.stop()

    def _queue(self, data):
        if not self.vcp.isconnected():
            return
        if not self.tx:
            self.tx = data
        elif len(self.tx) - self.sent + len(data) <= 1024:
            self.tx = self.tx[self.sent:] + data
            self.sent = 0

    def write(self, text):
        try:
            self._queue((text + "\r\n").encode())
        except (OSError, MemoryError):
            pass

    def help(self):
        try:
            self._queue(HELP)
        except (OSError, MemoryError):
            pass

    def flush(self):
        # Keep the offset when the USB host only accepts part of a packet.
        if not self.tx:
            return False
        try:
            if not self.vcp.isconnected():
                self.tx = b""
                self.sent = 0
                return False
            packet = memoryview(self.tx)[self.sent:self.sent + 96]
            count = self.vcp.send(packet, timeout=0)
            self.sent += count
            if self.sent == len(self.tx):
                self.tx = b""
                self.sent = 0
            return count > 0
        except (OSError, MemoryError):
            return False

    def trace(self, text, *args):
        try:
            if self.vcp.isconnected():
                if args:
                    text = text % args
                self.write("# TRACE " + text)
        except (OSError, MemoryError, TypeError, ValueError):
            pass

    def stop(self):
        self.countdown_end = None
        self.preview_stage = 0
        if self.led is not None:
            self.led.off()
        try:
            if self.stop_motion is not None:
                self.stop_motion()
        finally:
            try:
                self.tasks[0].stop()
            finally:
                self.tasks[1].stop()

    def busy(self):
        return (self.countdown_end is not None or self.preview_stage != 0 or
                (self.motion_active is not None and self.motion_active()))

    def request_course(self, now, source="USB r"):
        if self.start_course is None or self.busy():
            raise RuntimeError("Stop the current action before starting the course")
        if self.prepare_course is not None:
            self.prepare_course()
        self.countdown_end = ticks_add(now, COUNTDOWN_US)
        self.last_countdown = None
        self.trace("%s: 3 s course countdown armed", source)

    def _service_button(self, now):
        # Ignore a button held at startup. Debounce a fresh press.
        if self.button is None:
            return
        pressed = bool(self.button.value())
        if pressed != self.button_raw:
            self.button_raw = pressed
            self.button_changed_us = now
        elif (pressed != self.button_stable and
              ticks_diff(now, self.button_changed_us) >= BUTTON_DEBOUNCE_US):
            self.button_stable = pressed
            if pressed:
                if self.busy():
                    self.stop()
                    self.trace("Blue USER: stop or countdown cancel")
                    self.write("# LAB09 STOPPED")
                else:
                    self.request_course(now, "Blue USER")

    def _service_countdown(self, now):
        if self.countdown_end is None:
            return
        remaining = ticks_diff(self.countdown_end, now)
        if remaining <= 0:
            self.countdown_end = None
            if self.led is not None:
                self.led.off()
            self.start_course()
            self.write("# LAB09 COURSE START")
        else:
            seconds = (remaining + 999999) // 1000000
            if seconds != self.last_countdown:
                self.last_countdown = seconds
                self.trace("Place at CP0: %d s", seconds)
                if self.led is not None:
                    self.led.toggle()

    def _preview_pulse(self, now, speed, duration):
        self.preview_end = ticks_add(now, duration)
        for data in self.data:
            data.velocity_setpoint = -speed
            data.run_deadline_us = self.preview_end

    def _service_preview(self, now):
        if not self.preview_stage or ticks_diff(now, self.preview_end) < 0:
            return
        if self.preview_stage == 1:
            for task in self.tasks:
                task.stop()
            self.preview_stage = 2
            self.preview_end = ticks_add(now, 240000)
        elif self.preview_stage == 2:
            self.preview_stage = 3
            self._preview_pulse(now, 10.0, 150000)
        else:
            self.stop()
            self.write("Preview complete.")

    def report_profile(self):
        self.write("# LAB09 PROFILE BEGIN")
        try:
            if self.scheduler_profile is None:
                raise RuntimeError("Scheduler has no task_list.profile()")
            profile = self.scheduler_profile()
            if profile is not None:
                self.write(str(profile))
        except (TypeError, AttributeError, RuntimeError, MemoryError) as error:
            self.write("# LAB09 PROFILE UNAVAILABLE " + str(error))
        self.write("# LAB09 PROFILE END")

    def _idle_command(self, ch, now):
        if ch == 104:  # h
            self.help()
        elif ch == 112:  # p
            self.report_profile()
        elif ch == 110:  # n
            from observer import verify_design
            from ClosedLoop import verify_pi
            from taskmotor import TICKS_PER_WHEEL_REVOLUTION
            verify_design(TICKS_PER_WHEEL_REVOLUTION)
            verify_pi()
        elif ch in (49, 50) and self.select_track is not None:  # 1, 2
            fast = ch == 50
            speed = self.select_track(fast)
            self.write("Track: %s (%.0f rad/s wheel cap). Press r to start." %
                       ("fast" if fast else "slow", speed))
        elif ch in (51, 52, 53, 116) and self.select_steering is not None:  # 3/4/5/t
            self.write(self.select_steering(None if ch == 116 else ch - 51))
        elif ch == 114:  # r
            self.request_course(now)
        elif ch == 63 and self.read_bench is not None:  # ?
            self.write(self.read_bench())
        elif ch == 100 and self.start_bench is not None:  # d
            self.start_bench("wheels")
        elif ch in (102, 109, 118) and self.start_bench is not None:  # f, m, v
            kind = "line" if ch == 102 else "imu" if ch == 109 else "rev"
            self.start_bench(kind)
            if ch == 118:
                self.write("Bench rev: keep both wheels raised.")
                self.preview_stage = 1
                self._preview_pulse(now, 8.0, 90000)

    def taskuser_gen_fcn(self):
        self.help()
        # The boot pass queues help only; commands begin on the next release.
        yield
        while not self.system.exit_requested:
            now = ticks_us()
            try:
                stopped = False
                # Handle stop commands before releasing motion at the deadline.
                for _ in range(32):
                    if not self.vcp.any():
                        break
                    if self.vcp.recv(self.rx, timeout=0) != 1:
                        break
                    ch = self.rx[0]
                    if 65 <= ch <= 90:
                        ch += 32
                    if ch == 115 or ch == 101:  # s or e
                        self.stop()
                        stopped = True
                        if ch == 101:
                            self.system.exit_requested = True
                            self.write("# LAB09 EXIT")
                            break
                        self.write("# LAB09 STOPPED")
                    elif not stopped and not self.busy():
                        self._idle_command(ch, now)

                if not self.system.exit_requested:
                    if not stopped:
                        self._service_button(now)
                        # A queued s/e always gets serviced before motion starts.
                        if self.countdown_end is not None and not self.vcp.any():
                            self._service_countdown(now)
                        self._service_preview(now)
            except (ValueError, RuntimeError, OSError, MemoryError) as error:
                self.stop()
                self.write("# LAB09 ERROR " + str(error))
            self.flush()
            yield

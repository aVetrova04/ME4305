"""Turn debounced bumper edges into a sticky contact request for GPS."""

from array import array
from time import ticks_diff, ticks_ms
from pyb import disable_irq, enable_irq


class WallEventQueue:
    def __init__(self, capacity=16):
        self._items = array("H", [0] * capacity)
        self._read_index = 0
        self._write_index = 0
        self._count = 0

    def put(self, value, in_ISR=False):
        if self._count == len(self._items):
            return False
        self._items[self._write_index] = value
        self._write_index = (self._write_index + 1) % len(self._items)
        self._count += 1
        return True

    def get_nowait(self):
        irq_state = disable_irq()
        try:
            if self._count == 0:
                return None
            value = self._items[self._read_index]
            self._read_index = (self._read_index + 1) % len(self._items)
            self._count -= 1
            return value
        finally:
            enable_irq(irq_state)


class TaskWall:
    DEBOUNCE_MS = 30

    def __init__(self, switch_driver, event_queue, shared, pin):
        self.switch_driver = switch_driver
        self.event_queue = event_queue
        self.shared = shared
        self.pin = pin
        self.debounce = switch_driver.run()
        self.last_debounce_ms = ticks_ms()
        self.released_since_ms = None
        self.armed = True

    def update(self):
        now = ticks_ms()
        if ticks_diff(now, self.last_debounce_ms) >= self.DEBOUNCE_MS:
            next(self.debounce)
            self.last_debounce_ms = now

        # SwitchDriver sets bit 4 on release. The physical level also
        # covers a contact while ExtInt is masked by the debounce generator.
        pressed = self.pin.value() == 0
        event = self.event_queue.get_nowait()
        contact = pressed or (event is not None and (event & 0x10) == 0)
        self.shared.wall_pressed = pressed
        if contact:
            if self.armed:
                self.shared.wall = True
                self.armed = False
            self.released_since_ms = None
        elif self.released_since_ms is None:
            self.released_since_ms = now
        elif ticks_diff(now, self.released_since_ms) >= self.DEBOUNCE_MS:
            self.armed = True

    def stop(self):
        for callback in self.switch_driver._callbacks.values():
            callback.disable()

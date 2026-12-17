"""SwitchDriver owns the ISR in the queue. Triggers ``shared.wall`` on a press.
"""

from array import array
from pyb import disable_irq, enable_irq


class WallEventQueue:

    def __init__(self, capacity=16):
        capacity = int(capacity)
        if capacity < 2:
            raise ValueError("Wall event queue capacity must be at least 2")
        self._items = array("H", [0] * capacity)
        self._capacity = capacity
        self._read_index = 0
        self._write_index = 0
        self._count = 0
        self.overflow_count = 0

    def put(self, value, in_ISR=False):
        """Append one encoded SwitchDriver event; return False if full."""
        if self._count >= self._capacity:
            self.overflow_count += 1
            return False
        self._items[self._write_index] = int(value) & 0xFFFF
        self._write_index += 1
        if self._write_index >= self._capacity:
            self._write_index = 0
        self._count += 1
        return True

    def get_nowait(self):
        """Return the oldest event, or None when the queue is empty."""
        irq_state = disable_irq()
        try:
            if self._count == 0:
                return None
            value = self._items[self._read_index]
            self._read_index += 1
            if self._read_index >= self._capacity:
                self._read_index = 0
            self._count -= 1
            return value
        finally:
            enable_irq(irq_state)

    def any(self):
        return self._count > 0


class TaskWall:
    """Poll the debounced switch event stream and latch a shared wall flag.

    SwitchDriver encodes events as ``ISR_line | (pin_value << 4)``.  With the
    pull-up configuration used by SwitchDriver, a falling edge / pressed
    normally-open bumper switch reads low, so bit 4 is clear.  A release has
    bit 4 set and updates ``shared.wall_pressed`` without clearing the sticky
    ``shared.wall`` event flag.
    """

    def __init__(self, switch_driver, event_queue, shared=None,
                 switch_pins=()):
        self.switch_driver = switch_driver
        self.event_queue = event_queue
        self.shared = shared
        self.switch_pins = tuple(switch_pins)
        self.wall = False
        self.wall_pressed = False
        self.event_count = 0
        self.last_switch_id = None
        self.last_event = None
        self.queue_overflow_seen = 0
        self._released_samples = {pin.pin(): 2 for pin in self.switch_pins}
        self._debounce_generator = self.switch_driver.run()

    def clear(self):
        """Clear the sticky event flag after a consumer has handled it."""
        self.wall = False
        if self.shared is not None:
            self.shared.clear_wall_flag()

    def _record_event(self, event):
        event = int(event)
        pressed = (event & 0x10) == 0
        switch_id = event & 0x0F
        if pressed and switch_id in self._released_samples:
            if self._released_samples[switch_id] < 2:
                return
            self._released_samples[switch_id] = 0
        self.last_event = event
        self.last_switch_id = switch_id
        self.wall_pressed = pressed

        if self.shared is not None:
            self.shared.wall_pressed = pressed
            self.shared.wall_last_switch = switch_id

        if pressed:
            self.wall = True
            self.event_count += 1
            if self.shared is not None:
                self.shared.raise_wall_event(switch_id, event)

    def update(self):
        """Advance debounce logic once and process all queued edge events."""
        next(self._debounce_generator)

        while True:
            event = self.event_queue.get_nowait()
            if event is None:
                break
            self._record_event(event)

        self.queue_overflow_seen = self.event_queue.overflow_count
        # Reconcile levels while the edge interrupt is masked. Require two
        # released polls before the same switch can latch another press.
        if self.switch_pins:
            self.wall_pressed = False
            for pin in self.switch_pins:
                switch_id = pin.pin()
                if pin.value() == 0:
                    self.wall_pressed = True
                    self._record_event(switch_id)
                    self._released_samples[switch_id] = 0
                else:
                    self._released_samples[switch_id] = min(2, self._released_samples[switch_id] + 1)
        if self.shared is not None:
            self.wall = self.shared.wall
            self.shared.wall_pressed = self.wall_pressed
        return self.wall

    def stop(self):
        """Disable all configured edge interrupts during program shutdown."""
        for callback in self.switch_driver._callbacks.values():
            callback.disable()

    def taskwall_gen_fcn(self):
        """cotask generator: service the event source and always yield."""
        while True:
            self.update()
            yield self.wall

taskwall = TaskWall

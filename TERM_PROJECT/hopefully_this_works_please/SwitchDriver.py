from pyb import ExtInt, Pin, enable_irq, disable_irq
from array import array


# Debounce up to 16 switches on distinct ExtInt lines.
class SwitchDriver:
    # Events encode the ISR line in bits 0-3 and release in bit 4.
    def __init__(self, event_queue: object, switches: object) -> None:
        self._event_queue = event_queue

        self._pins = {switch.pin(): switch for switch in switches}

        # Current and previous 16-bit masks enforce a two-pass debounce.
        self._db_mask = array("H", [0x0000, 0x0000])
        self._callbacks = {}
        irq_state = disable_irq()
        try:
            for switch in switches:
                self._callbacks[switch.pin()] = ExtInt(
                    switch, ExtInt.IRQ_RISING_FALLING, Pin.PULL_UP, self._callback
                )
        finally:
            enable_irq(irq_state)

    def _callback(self, ISR_src):
        self._db_mask[0] |= 1 << ISR_src

        self._callbacks[ISR_src].disable()

        self._event_queue.put(ISR_src | (self._pins[ISR_src].value() << 4),
                              in_ISR=True)

    # Schedule at 30 ms or longer to allow the switches to debounce.
    def run(self):
        while True:
            irq_state = disable_irq()
            reenable_mask = self._db_mask[1]
            self._db_mask[1], self._db_mask[0] = self._db_mask[0], 0x0000
            enable_irq(irq_state)

            # Reenable lines whose two-pass debounce has elapsed.
            for isr_src in self._callbacks:
                if reenable_mask & (1 << isr_src):
                    self._callbacks[isr_src].enable()

            yield

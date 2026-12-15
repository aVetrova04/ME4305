from pyb import ExtInt, Pin, enable_irq, disable_irq
from array import array


# A task compatible with cotask.py that handles debounce for up to 16 switches
# connected to different ExtInt ISR lines.
class SwitchDriver:

    # Create a task object using a defined set of switch pins and a queue
    # to store edge events.
    #
    # Params:
    #    event_queue A queue object used to hold switch event flags. Each
    #                flag is represented by a byte. The lower nibble describes
    #                the ISR line and b4 encodes the switch transition:
    #                - b4 clear describes a falling edge (a switch press)
    #                - b4 set describes a rising edge (a switch release)
    #    switches A collection of pyb.Pin objects used to read the switches. All
    #             switches must use unique ISR lines.
    #
    def __init__(self, event_queue: object, switches: object) -> None:
        # A Queue used to store edge detection events
        self._event_queue = event_queue

        # A dictionary used to map pin numbers (ISR lines) to Pin objects
        self._pins = {switch.pin(): switch for switch in switches}

        # A dictionary used to map pin numbers (ISR lines) to ExtInt objects
        # All ISRs use the same callback function
        self._callbacks = {
            switch.pin(): ExtInt(
                switch,
                ExtInt.IRQ_RISING_FALLING,
                Pin.PULL_UP,
                self._callback,
            )
            for switch in switches
        }

        # An array of two 16-bit integers used to store current and previous
        # debounce states. A one in any position indicates that switch has
        # recently been pressed or released. The previous state must be retained
        # to guarantee that the task iterates twice before reenabling callbacks
        # so that the debounce time is greater than the task period instead of
        # less than the task period.
        #
        #     self._db_mask[0] = current debounce state
        #     self._db_mask[1] = previous debounce state
        #
        self._db_mask = array("H", [0x0000, 0x0000])

    # This callback runs on the first rising or falling edge associated with a
    # press or release on any of the switches. When the callback runs the ISR
    # line is passed in as an integer.
    def _callback(self, ISR_src):

        # Set the debounce state to include the channel which triggered this
        # ISR cycle.
        self._db_mask[0] |= 1 << ISR_src

        # Disable the callback on this channel so that no more interrupts
        # occur until after the debounce period.
        self._callbacks[ISR_src].disable()

        # Put the event into the event queue so that other tasks can know
        # a press or release occurred.
        self._event_queue.put(ISR_src | (self._pins[ISR_src].value() << 4),
                              in_ISR=True)

    # This task should be scheduled with a period equal to or greater than
    # the expected debounce period for the switches. A period of at least 30
    # ms is recommended.
    def run(self):
        # This task has only one state
        while True:
            # Begin critical section
            irq_state = disable_irq()

            # Remember the mask so that appropriate lines can be reenabled
            reenable_mask = self._db_mask[1]

            # Shift the current debounce state to previous state and reset
            # the current state to zero.
            self._db_mask[1], self._db_mask[0] = self._db_mask[0], 0x0000

            # End critical section
            enable_irq(irq_state)

            # Check which channels have pending debounce by examining the
            # remembered mask representing debounce states. Reenable any
            # channels that are due.
            for isr_src in self._callbacks:
                if reenable_mask & (1 << isr_src):
                    self._callbacks[isr_src].enable()

            yield
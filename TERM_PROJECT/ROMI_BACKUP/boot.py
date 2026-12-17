from pyb import Pin

# Keep the drivers asleep and PWM low until the hardware timers are configured.
Pin(Pin.cpu.C6, Pin.OUT_PP, value=0)
Pin(Pin.cpu.C7, Pin.OUT_PP, value=0)
Pin(Pin.cpu.B14, Pin.OUT_PP, value=0)
Pin(Pin.cpu.B3, Pin.OUT_PP, value=0)

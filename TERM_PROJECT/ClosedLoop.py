class ClosedLoop:

    def __init__(self):
        self.kp = 0
        self.ki = 0
        self.vel_need = 0

        self.vel_now = 0
        self.v_min = 0
        self.v_max = 0

        self.error_prev = 0
        self.error_now = 0
        self.integral = 0

    def set_vel(self, vel):
        self.vel_need = vel

    def set_kp(self, kp):
        self.kp = kp

    def set_ki(self, ki):
        self.ki = ki

    def set_lim(self, v_min, v_max):
        self.v_min = v_min
        self.v_max = v_max

    def reset(self):
        self.error_prev = 0
        self.error_now = 0
        self.integral = 0

    def update(self, meas):
        self.vel_now = meas

        self.error_now = self.vel_need - self.vel_now

        voltage = self.kp * self.error_now + self.ki * self.integral

        voltage_sat = max(self.v_min, min(voltage, self.v_max))

        # Saturation-aware integral update
        residual = voltage_sat - voltage

        if residual == 0 or residual * self.error_now > 0:
            self.integral += self.error_now

        self.error_prev = self.error_now

        return voltage_sat


def verify_pi():
    """Check the runtime PI arithmetic, voltage limits, and reset."""
    controller = ClosedLoop()
    controller.set_kp(0.5)
    controller.set_ki(0.25)
    controller.set_lim(-1.0, 1.0)
    controller.set_vel(2.0)

    # Measurement, expected voltage, and expected per-sample error sum.
    samples = (
        (1, 0.5, 1), (1, 0.75, 2), (-2, 1.0, 2),
        (3, 0.0, 1), (6, -1.0, 1), (1, 0.75, 2),
    )
    for measurement, voltage, integral in samples:
        if controller.update(measurement) != voltage or controller.integral != integral:
            raise ValueError("Lab09 PI numeric check failed")
    controller.reset()
    if controller.integral != 0 or controller.update(1) != 0.5:
        raise ValueError("Lab09 PI reset check failed")
    print("# LAB09 PI PASS")

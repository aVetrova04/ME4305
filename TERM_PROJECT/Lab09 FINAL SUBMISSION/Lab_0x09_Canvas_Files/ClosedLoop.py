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

        # Velocity error
        self.error_now = self.vel_need - self.vel_now

        # PI control
        voltage = self.kp * self.error_now + self.ki * self.integral

        # Voltage saturation
        voltage_sat = max(self.v_min, min(voltage, self.v_max))

        # Saturation-aware integral update
        residual = voltage_sat - voltage

        if residual == 0 or residual * self.error_now > 0:
            self.integral += self.error_now

        # Save current error
        self.error_prev = self.error_now

        return voltage_sat
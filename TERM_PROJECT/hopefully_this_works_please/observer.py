"""Fixed-period encoder and voltage observer for each wheel."""

from math import pi

OBSERVER_PERIOD_MS = 10


class Observer:
    """Estimate angular speed, displacement and disturbance at 10 ms."""

    def __init__(self, encoder, ticks_per_wheel_rev):
        self.encoder = encoder
        self.radians_per_tick = 2.0 * pi / ticks_per_wheel_rev
        self.reset()

    def get_displacement_rad(self):
        return self.encoder.get_total_position() * self.radians_per_tick

    def get_velocity_rad_s(self):
        return self.velocity_rad_s

    def reset(self):
        self.velocity_rad_s = 0.0
        self.position_rad = self.get_displacement_rad()
        self.disturbance = 0.0

    def update(self, applied_voltage_V, measured_position_rad):
        speed = self.velocity_rad_s
        position = self.position_rad
        disturbance = self.disturbance
        # Ao and Bo from the 10 ms design, with the innovation factored out.
        innovation = measured_position_rad - position
        self.velocity_rad_s = (
            0.9555630362682842 * speed + 6.493845292982613 * innovation
            + 0.009776132020977461 * disturbance + 0.12828951429346333 * applied_voltage_V
        )
        self.position_rad = (
            measured_position_rad - 0.4659332238424003 * innovation
            + 0.009776132020977464 * speed + 0.00004925095538495825 * disturbance
            + 0.0006463068554380658 * applied_voltage_V
        )
        self.disturbance = disturbance + 8.342993098117972 * innovation

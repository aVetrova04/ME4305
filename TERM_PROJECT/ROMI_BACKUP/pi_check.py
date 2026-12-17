from ClosedLoop import ClosedLoop


def configured_controller():
    # Small test limits make both saturation directions easy to exercise.
    control = ClosedLoop()
    control.set_vel(0)
    control.set_kp(2)
    control.set_ki(1)
    control.set_lim(-3, 3)
    return control


def expect(control, measurement, voltage, total, label):
    if control.update(measurement) != voltage or control.integral != total:
        raise ValueError("PI numeric check failed: " + label)


def verify_pi():
    # The first update uses the old integral; the second uses its new value.
    control = configured_controller()
    expect(control, -0.5, 1.0, 0.5, "accumulate")
    expect(control, -0.5, 1.5, 1.0, "use previous integral")

    control.reset()
    expect(control, -2, 3, 0, "upper_hold")
    expect(control, 2, -3, 0, "lower_hold")

    # The command stays saturated on this tick, but the error helps unwind it.
    control.integral = 5
    expect(control, 0.5, 3, 4.5, "upper_unwind")
    control.integral = -5
    expect(control, -0.5, -3, -4.5, "lower_unwind")

    other = configured_controller()
    if other.integral != 0 or control.integral == 0:
        raise ValueError("PI numeric check failed: isolation")
    control.reset()
    if (control.integral != 0 or control.error_now != 0 or
            control.error_prev != 0):
        raise ValueError("PI numeric check failed: reset")
    expect(control, 0, 0, 0, "zero output after reset")
    print("# LAB09 PI PASS accumulate upper_hold lower_hold upper_unwind lower_unwind reset isolation")

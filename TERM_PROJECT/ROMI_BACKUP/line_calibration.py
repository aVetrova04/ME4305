# Store 0-4095 ADC counts in driver channel order for black and white.
# Convert ulab arrays to lists with .tolist() before saving.

import json


def validate_calibration(calibration, channels, min_span, adc_max=4095):
    white = calibration["white"]
    black = calibration["black"]

    n = len(channels)

    if n != 8 or list(calibration["channels"]) != list(channels):
        raise ValueError("Calibration must match all 8 configured channels")

    if len(white) != n or len(black) != n:
        raise ValueError("Calibration arrays must each contain 8 values")

    if not 0 < min_span <= adc_max:
        raise ValueError("Invalid minimum calibration span")

    for w, b in zip(white, black):
        if not (0 <= w < b <= adc_max):
            raise ValueError("Invalid black/white ADC values")
        if b - w < min_span:
            raise ValueError("Insufficient black/white contrast")

    return calibration


def save_calibration(filename, calibration, channels, min_span, adc_max=4095):
    validate_calibration(calibration, channels, min_span, adc_max)
    with open(filename, "w") as file:
        json.dump(calibration, file)


def load_calibration(filename, channels, min_span, adc_max=4095):
    with open(filename, "r") as file:
        calibration = json.load(file)
    validate_calibration(calibration, channels, min_span, adc_max)
    return calibration


# Use the driver channel numbers and matching black/white measurements.
# calibration = {"channels": channels, "black": black, "white": white}
# save_calibration("line_calibration.json", calibration, channels, min_span=10)

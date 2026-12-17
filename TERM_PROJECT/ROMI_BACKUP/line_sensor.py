from pyb import ADC


# Printed QTR sensor numbers, not MCU pin names or ADC peripheral numbers.
CHANNELS = [3, 4, 5, 6, 7, 8, 9, 10]

# Positive is Romi's left; negative is Romi's right.
# Channel 7 is the center of the complete 13-channel array.
SENSOR_POSITIONS_MM = [16, 12, 8, 4, 0, -4, -8, -12]

# Reject weak signals from bare-white ADC noise.
MIN_TOTAL_LINE_WEIGHT = 0.1
MIN_TAPE_CONTRAST_COUNTS = 20


class LineSensor:
    """Eight-channel calibrated analog reflectance sensor."""

    def __init__(self, pins, black, white, min_span=10, samples=2):
        if len(pins) != len(CHANNELS):
            raise ValueError("Exactly eight ADC pins are required")
        if len(black) != len(CHANNELS):
            raise ValueError("Expected eight black calibration values")
        if len(white) != len(CHANNELS):
            raise ValueError("Expected eight white calibration values")
        if samples < 1:
            raise ValueError("samples must be positive")

        self.adcs = [ADC(pin) for pin in pins]
        self.black = list(black)
        self.white = list(white)
        self.min_span = min_span
        self.samples = samples

        for w, b in zip(self.white, self.black):
            if not (0 <= w < b <= 4095):
                raise ValueError("Expected white < black on every channel")
            if b - w < min_span:
                raise ValueError("Insufficient calibration contrast")

        self.raw = [0] * len(CHANNELS)
        self.weights = [0.0] * len(CHANNELS)
        self.centroid_mm = None
        self.total_weight = 0.0
        self.robust_centroid = False
        self.peak_weight = 0.0

    def read_raw(self):
        """Read and average each channel; returns ADC counts."""
        for i, adc in enumerate(self.adcs):
            total = 0
            for _ in range(self.samples):
                total += adc.read()
            self.raw[i] = total / self.samples
        return self.raw

    def update(self):
        """Return centroid in mm, or None if no line weight is detected."""
        self.read_raw()

        weighted_sum = 0.0
        total_weight = 0.0
        peak = 0.0
        strongest = 0

        for i in range(len(CHANNELS)):
            reading = self.raw[i]
            span = self.black[i] - self.white[i]
            contrast = reading - self.white[i]
            if self.robust_centroid and contrast < MIN_TAPE_CONTRAST_COUNTS:
                contrast = 0
            weight = contrast / span
            weight = max(0.0, min(1.0, weight))

            self.weights[i] = weight
            if weight > peak:
                peak, strongest = weight, i
            total_weight += weight
            weighted_sum += weight * SENSOR_POSITIONS_MM[i]

        self.peak_weight = peak
        if self.robust_centroid:
            # Let one concentrated edge reading qualify without allowing
            # scattered low readings to pull the centroid across the bar.
            minimum_peak = 0.10 if self.centroid_mm is not None else 0.16
            if peak < minimum_peak:
                self.total_weight = 0.0
                self.centroid_mm = None
                return None
            floor = max(0.06, 0.18 * peak)
            start, end = strongest, strongest
            while start > 0 and self.weights[start - 1] > floor:
                start -= 1
            while end + 1 < len(CHANNELS) and self.weights[end + 1] > floor:
                end += 1
            total_weight = 0.0
            weighted_sum = 0.0
            for i in range(start, end + 1):
                weight = self.weights[i] - floor
                total_weight += weight
                weighted_sum += weight * SENSOR_POSITIONS_MM[i]
            self.total_weight = total_weight
            self.centroid_mm = weighted_sum / total_weight
            return self.centroid_mm

        self.total_weight = total_weight

        if total_weight < MIN_TOTAL_LINE_WEIGHT:
            self.centroid_mm = None
            return None

        self.centroid_mm = weighted_sum / total_weight
        return self.centroid_mm

"""
linesensor.py
Driver for Pololu QTRX-HD-11A analog reflectance sensor array
Configured for emitters always ON (CTRL pins tied to 3.3V)

Returns:
- Raw ADC readings
- Calibrated readings (0–1000)
- Line position (0–10000 for 11 sensors)
"""

from pyb import Pin, ADC
import utime


class LineSensor:

    def __init__(self, pin_list, samples=4):
        """
        pin_list : list of ADC pin names as strings (e.g. ['B0','A4',...])
        samples  : number of ADC samples per read (oversampling)
        """

        # Create ADC objects
        self._adc = [ADC(Pin(pin)) for pin in pin_list]

        self._num = len(pin_list)
        self._samples = samples

        # Calibration storage
        self._min = [4095] * self._num
        self._max = [0] * self._num

    # -------------------------------------------------
    # Read raw ADC values (with oversampling)
    # -------------------------------------------------
    def read_raw(self):
        values = []

        for adc in self._adc:
            total = 0
            for _ in range(self._samples):
                total += adc.read()

            avg = total // self._samples
            values.append(avg)

        return values

    # -------------------------------------------------
    # Calibrate sensors
    # Call repeatedly while sweeping over black + white
    # -------------------------------------------------
    def calibrate(self, duration=3000):
        start = utime.ticks_ms()

        while utime.ticks_diff(utime.ticks_ms(), start) < duration:
            values = self.read_raw()

            for i in range(len(values)):
                if values[i] < self._min[i]:
                    self._min[i] = values[i]
                if values[i] > self._max[i]:
                    self._max[i] = values[i]

    # -------------------------------------------------
    # Return calibrated values scaled 0–1000
    # -------------------------------------------------
    def read_calibrated(self):
        raw = self.read_raw()
        calibrated = []

        for i in range(len(raw)):
            denominator = self._max[i] - self._min[i]
            if denominator == 0:
                value = 0
            else:
                value = (raw[i] - self._min[i]) * 1000 / denominator

            if value < 0:
                value = 0
            elif value > 1000:
                value = 1000

            calibrated.append(value)

        return calibrated

    # -------------------------------------------------
    # Compute line position (centroid)
    # Returns:
    #   0        -> far left
    #   5000     -> center (for 11 sensors)
    #   10000    -> far right
    #   None     -> line lost
    # -------------------------------------------------
    def read_line_position(self):
        values = self.read_calibrated()

        numerator = 0
        denominator = 0

        for i in range(self._num):
            numerator += values[i] * (i * 1000)
            denominator += values[i]

        if denominator == 0:
            return None  # Line not detected

        return numerator // denominator

    # -------------------------------------------------
    # Optional: Reset calibration
    # -------------------------------------------------
    def reset_calibration(self):
        self._min = [4095] * self._num
        self._max = [0] * self._num

        
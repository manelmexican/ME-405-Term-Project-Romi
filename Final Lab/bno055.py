# bno055.py
# BNO055 IMU Driver for ME405

from pyb import I2C
from time import sleep_ms
import struct


class BNO055:
    """Driver for BNO055 IMU using I2C"""

    # Default I2C address
    ADDRESS = 0x28

    # ---- Register Addresses ----
    OPR_MODE = 0x3D
    CALIB_STAT = 0x35

    EULER_H_LSB = 0x1A
    GYRO_DATA_X_LSB = 0x14

    CALIB_DATA_START = 0x55
    CALIB_DATA_LENGTH = 22

    # ---- Operating Modes ----
    CONFIG_MODE = 0x00
    NDOF_MODE = 0x0C
    IMU_MODE = 0x08

    def __init__(self, i2c: I2C):
        """Initialize BNO055 with preconfigured I2C object"""
        self.i2c = i2c

        # Put into config mode initially
        self.set_mode(self.CONFIG_MODE)
        sleep_ms(25)

    # ----------------------------------------------------------
    # Low-level helpers
    # ----------------------------------------------------------

    def write_register(self, reg, value):
        self.i2c.mem_write(value, self.ADDRESS, reg)

    def read_register(self, reg, length=1):
        return self.i2c.mem_read(length, self.ADDRESS, reg)

    # ----------------------------------------------------------
    # Operating Mode
    # ----------------------------------------------------------

    def set_mode(self, mode):
        """Change operating mode"""
        self.write_register(self.OPR_MODE, mode)
        sleep_ms(25)

    # ----------------------------------------------------------
    # Calibration Status
    # ----------------------------------------------------------

    def get_calibration_status(self):
        """Returns tuple: (sys, gyro, accel, mag)"""
        data = self.read_register(self.CALIB_STAT, 1)
        status = data[0]

        sys = (status >> 6) & 0x03
        gyro = (status >> 4) & 0x03
        accel = (status >> 2) & 0x03
        mag = status & 0x03

        return sys, gyro, accel, mag

    # ----------------------------------------------------------
    # Calibration Coefficients
    # ----------------------------------------------------------

    def read_calibration_coeffs(self):
        """Read 22 bytes of calibration data"""
        return self.read_register(self.CALIB_DATA_START,
                                  self.CALIB_DATA_LENGTH)

    def write_calibration_coeffs(self, data):
        """Write 22 bytes of calibration data"""
        if len(data) != self.CALIB_DATA_LENGTH:
            raise ValueError("Calibration data must be 22 bytes")

        self.set_mode(self.CONFIG_MODE)
        sleep_ms(25)

        self.i2c.mem_write(data,
                           self.ADDRESS,
                           self.CALIB_DATA_START)

        sleep_ms(10)

    # ----------------------------------------------------------
    # Euler Angles
    # ----------------------------------------------------------

    def read_euler(self):
        """
        Returns heading, roll, pitch in degrees
        """
        data = self.read_register(self.EULER_H_LSB, 6)

        heading, roll, pitch = struct.unpack('<hhh', data)

        # Scale factor per datasheet
        heading /= 16.0
        roll /= 16.0
        pitch /= 16.0

        return heading, roll, pitch

    def read_heading(self):
        """Returns heading only (degrees)"""
        heading, _, _ = self.read_euler()
        return heading

    # ----------------------------------------------------------
    # Gyroscope (Angular Velocity)
    # ----------------------------------------------------------

    def read_gyro(self):
        """
        Returns angular velocity (deg/s)
        """
        data = self.read_register(self.GYRO_DATA_X_LSB, 6)

        gx, gy, gz = struct.unpack('<hhh', data)

        gx /= 16.0
        gy /= 16.0
        gz /= 16.0

        return gx, gy, gz

    def read_yaw_rate(self):
        """Returns yaw rate (deg/s)"""
        _, _, gz = self.read_gyro()
        return gz
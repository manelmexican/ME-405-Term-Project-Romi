# task_imu.py
# IMU Task for ME405

from task_share import Share
from time import sleep_ms
import micropython
import math

S0_INIT = micropython.const(0)
S1_RUN  = micropython.const(1)


class task_imu:

    def __init__(self, imu,
                 psi_share: Share,
                 psi_dot_share: Share,
                 period=20):
        """
        imu           : BNO055 object
        psi_share     : Share for heading (rad)
        psi_dot_share : Share for yaw rate (rad/s)
        period        : task period (ms)
        """

        self._imu = imu
        self._psi_share = psi_share
        self._psi_dot_share = psi_dot_share
        self._period = period

        self._state = S0_INIT

    # ----------------------------------------------------------

    def run(self):
        """Generator function"""

        while True:

            # ------------------------------
            # INIT STATE
            # ------------------------------
            if self._state == S0_INIT:

                # Set fusion mode
                self._imu.set_mode(self._imu.NDOF_MODE)

                sleep_ms(100)

                self._state = S1_RUN

            # ------------------------------
            # RUN STATE
            # ------------------------------
            elif self._state == S1_RUN:

                # Read heading (deg)
                heading_deg = self._imu.read_heading()

                # Read yaw rate (deg/s)
                yaw_rate_deg = self._imu.read_yaw_rate()

                # Convert to radians
                heading_rad = math.radians(heading_deg)
                yaw_rate_rad = math.radians(yaw_rate_deg)

                # Update shares
                self._psi_share.put(heading_rad)
                self._psi_dot_share.put(yaw_rate_rad)

            # Yield to scheduler
            yield self._period
"""Complementary filter for one tilt axis. Imports only math."""
import math


class Complementary:
    """est_k = alpha (est_(k-1) + gyro_k / fs) + (1 - alpha) acc_k."""

    def __init__(self, alpha, fs):
        self.alpha = alpha
        self.fs = fs
        self.est = None

    def update(self, gyro_dps, acc_deg):
        if self.est is None:
            # Start from the accelerometer angle.
            self.est = acc_deg
            return self.est
        a = self.alpha
        self.est = a * (self.est + gyro_dps / self.fs) + (1 - a) * acc_deg
        return self.est


def accel_pitch_deg(ax, ay, az):
    """Pitch angle from a 3-axis accelerometer, degrees."""
    return math.degrees(math.atan2(-ax, math.sqrt(ay * ay + az * az)))


def accel_roll_deg(ay, az):
    """Roll angle from a 3-axis accelerometer, degrees."""
    return math.degrees(math.atan2(ay, az))

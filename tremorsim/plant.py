"""Synthetic handle motion and IMU model (simulation only)."""
import math
import random

from .scenarios import interp


class Handle:
    """Handle angle = voluntary sine + tremor sine with interpolated frequency and amplitude."""

    def __init__(self, scn, plant_hz):
        self.knots = scn["tremor"]
        self.vf, self.va = scn["voluntary"]
        self.dt = 1.0 / plant_hz
        self.phase = 0.0
        self.j = 0
        self.t = 0.0
        self.last = 0.0
        self.theta = 0.0

    def step(self, i):
        """Return theta_h at step i (t = i dt). Integrate the tremor phase."""
        self.t = i * self.dt
        # Move the knot cursor forward, then interpolate inside one segment.
        while self.j + 2 < len(self.knots) and self.t > self.knots[self.j + 1][0]:
            self.j += 1
        f, a = interp(self.knots[self.j:self.j + 2], self.t)
        if i:
            self.phase += 2 * math.pi * f * self.dt
        self.last = self.theta
        self.theta = self.va * math.sin(2 * math.pi * self.vf * self.t) + a * math.sin(self.phase)
        return self.theta

    def rate(self):
        """Return d(theta_h)/dt as a backward difference over one plant step."""
        return (self.theta - self.last) / self.dt


class IMU:
    """gyro = rate + bias + N(0, 0.05); accel angle = theta + N(0, 0.5)."""

    def __init__(self, bias, seed, gyro_sd=0.05, acc_sd=0.5):
        self.rnd = random.Random(seed)
        self.bias = bias
        self.gyro_sd = gyro_sd
        self.acc_sd = acc_sd

    def read(self, theta, rate):
        g = rate + self.bias + self.rnd.gauss(0, self.gyro_sd)
        return g, theta + self.rnd.gauss(0, self.acc_sd)

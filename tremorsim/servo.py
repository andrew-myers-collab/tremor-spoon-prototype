"""Hobby servo model (simulation only): hold, dead time, lag, rate, range, quantization."""
import math

from . import config as C


class Servo:
    def __init__(self, plant_hz=C.PLANT_HZ, tau=C.SERVO_TAU, dead=C.SERVO_DEAD,
                 rate=C.SERVO_RATE, rng=C.SERVO_RANGE, quant=C.SERVO_QUANT, hz=C.SERVO_HZ):
        self.dt = 1.0 / plant_hz
        self.hold_steps = round(plant_hz / hz)
        self.k = 1 - math.exp(-self.dt / tau)  # exact first-order step
        self.max_step = rate * self.dt
        self.rng = rng
        self.quant = quant
        self.delay = [0.0] * round(dead * plant_hz)  # dead-time line
        self.i = 0
        self.held = 0.0
        self.y = 0.0
        self.sat = 0

    def step(self, cmd):
        """Advance one plant step with the current controller command; return the angle."""
        if self.i % self.hold_steps == 0:
            self.held = cmd
        self.i += 1
        self.delay.append(self.held)
        u = self.delay.pop(0)
        dy = (u - self.y) * self.k
        limited = abs(dy) > self.max_step
        if limited:
            dy = math.copysign(self.max_step, dy)
        y = self.y + dy
        if abs(y) >= self.rng:
            y = math.copysign(self.rng, y)
            limited = True
        self.y = y
        self.sat += limited
        return self.output()

    def output(self):
        return round(self.y / self.quant) * self.quant

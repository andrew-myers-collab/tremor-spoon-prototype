"""Phase and gain compensation and the servo command. Imports only math.

The caller passes in the filter objects and the config module, so this file
needs no other import and runs on CircuitPython unchanged.
"""
import math


def total_delay(dead, servo_hz, fs):
    """D = servo dead time + half a hold period + one controller sample."""
    return dead + 0.5 / servo_hz + 1.0 / fs


def servo_response(f, tau, delay):
    """Return (magnitude, phase) of 1 / (1 + j 2 pi f tau) times e^(-j 2 pi f D)."""
    w = 2 * math.pi * f
    return 1.0 / math.sqrt(1 + (w * tau) ** 2), -math.atan(w * tau) - w * delay


def compensation(f_hat, bp_mag, bp_ph, cfg):
    """Return (advance rad, gain) for the band-pass response at f_hat."""
    d = total_delay(cfg.SERVO_DEAD, cfg.SERVO_HZ, cfg.FS)
    s_mag, s_ph = servo_response(f_hat, cfg.SERVO_TAU, d)
    return -bp_ph - s_ph, min(cfg.GAIN_CAP, 1.0 / (bp_mag * s_mag))


def command(W1, W2, p, advance, gain, limit, mode):
    """Return the servo command in degrees (the negative of the predicted tremor)."""
    if mode != "cancel":
        return 0.0
    a = math.sqrt(W1 * W1 + W2 * W2)
    cmd = -gain * a * math.sin(p + math.atan2(W2, W1) + advance)
    return max(-limit, min(limit, cmd))


class Canceller:
    """IMU sample in, servo command out: attitude, band-pass, WFLC, prediction."""

    def __init__(self, cfg, att, bp, wflc, bp_response):
        self.cfg = cfg
        self.att = att
        self.bp = bp
        self.wflc = wflc
        self.bp_response = bp_response  # function f -> (mag, phase)
        self.mode = "cancel"

    def step(self, gyro_dps, acc_deg):
        est = self.att.update(gyro_dps, acc_deg)
        self.wflc.update(self.bp.step(est))
        w = self.wflc
        mag, ph = self.bp_response(w.f_hat())
        adv, g = compensation(w.f_hat(), mag, ph, self.cfg)
        return command(w.W1, w.W2, w.p, adv, g, self.cfg.SERVO_RANGE, self.mode)

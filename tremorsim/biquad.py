"""RBJ cookbook biquads (W3C Audio EQ Cookbook). Imports only math."""
import math


def _coeffs(f0, fs, q, high):
    w = 2 * math.pi * f0 / fs
    c = math.cos(w)
    alpha = math.sin(w) / (2 * q)
    a0 = 1 + alpha
    if high:
        b0 = (1 + c) / 2
        b1 = -(1 + c)
    else:
        b0 = (1 - c) / 2
        b1 = 1 - c
    # Return (b0, b1, b2, a1, a2), normalized so that a0 = 1.
    return (b0 / a0, b1 / a0, b0 / a0, -2 * c / a0, (1 - alpha) / a0)


def highpass(f0, fs, q):
    return _coeffs(f0, fs, q, True)


def lowpass(f0, fs, q):
    return _coeffs(f0, fs, q, False)


def response(co, f, fs):
    """Return (magnitude, phase in rad) of one biquad at frequency f."""
    b0, b1, b2, a1, a2 = co
    w = 2 * math.pi * f / fs
    c1, s1, c2, s2 = math.cos(w), math.sin(w), math.cos(2 * w), math.sin(2 * w)
    # z^-1 = cos w - j sin w
    nr, ni = b0 + b1 * c1 + b2 * c2, -(b1 * s1 + b2 * s2)
    dr, di = 1 + a1 * c1 + a2 * c2, -(a1 * s1 + a2 * s2)
    mag = math.sqrt(nr * nr + ni * ni) / math.sqrt(dr * dr + di * di)
    return mag, math.atan2(ni, nr) - math.atan2(di, dr)


def chain_response(sections, f, fs):
    """Return (magnitude, phase) of biquads in series."""
    mag, ph = 1.0, 0.0
    for co in sections:
        m, p = response(co, f, fs)
        mag *= m
        ph += p
    return mag, ph


class Biquad:
    """One biquad in direct form I."""

    def __init__(self, co):
        self.co = co
        self.x1 = self.x2 = self.y1 = self.y2 = 0.0

    def step(self, x):
        b0, b1, b2, a1, a2 = self.co
        y = b0 * x + b1 * self.x1 + b2 * self.x2 - a1 * self.y1 - a2 * self.y2
        self.x2, self.x1 = self.x1, x
        self.y2, self.y1 = self.y1, y
        return y


def bandpass_sections(fs, lo, hi, q):
    """Return the high-pass at lo then the low-pass at hi."""
    return [highpass(lo, fs, q), lowpass(hi, fs, q)]


class Chain:
    """Biquads in series."""

    def __init__(self, sections):
        self.stages = [Biquad(co) for co in sections]

    def step(self, x):
        for st in self.stages:
            x = st.step(x)
        return x

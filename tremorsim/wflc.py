"""Weighted-frequency Fourier linear combiner, one harmonic. Imports only math."""
import math

TWO_PI = 2 * math.pi


class WFLC:
    def __init__(self, fs, mu0, mu1, f_init, f_lo, f_hi, p_ref=12.5, p_alpha=0.005, p_floor=0.05):
        self.fs = fs
        # Power normalization of the frequency step: mu0_k = mu0 p_ref / max(P_k, p_floor).
        self.p_ref = p_ref
        self.p_alpha = p_alpha
        self.p_floor = p_floor
        self.pw = 1.0
        self.mu0 = mu0
        self.mu1 = mu1
        self.w_lo = TWO_PI * f_lo / fs
        self.w_hi = TWO_PI * f_hi / fs
        self.w0 = TWO_PI * f_init / fs
        self.W1 = 0.0
        self.W2 = 0.0
        self.p = 0.0

    def update(self, s):
        """Take one band-passed sample; return the estimate y_k."""
        # Running power of s; a weak signal gets a larger frequency step.
        self.pw = (1 - self.p_alpha) * self.pw + self.p_alpha * s * s
        mu0 = self.mu0 * self.p_ref / max(self.pw, self.p_floor)
        self.p = (self.p + self.w0) % TWO_PI
        sp, cp = math.sin(self.p), math.cos(self.p)
        y = self.W1 * sp + self.W2 * cp
        e = s - y
        w0 = self.w0 + 2 * mu0 * e * (self.W1 * cp - self.W2 * sp)
        self.w0 = min(self.w_hi, max(self.w_lo, w0))
        self.W1 += 2 * self.mu1 * e * sp
        self.W2 += 2 * self.mu1 * e * cp
        return y

    def f_hat(self):
        return self.w0 * self.fs / TWO_PI

    def amplitude(self):
        return math.sqrt(self.W1 * self.W1 + self.W2 * self.W2)

    def phase(self):
        return math.atan2(self.W2, self.W1)

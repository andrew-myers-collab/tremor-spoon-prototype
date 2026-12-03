import math
import random
import unittest

from tremorsim import config as C
from tremorsim import predict
from tremorsim.attitude import Complementary
from tremorsim.biquad import Chain, chain_response, highpass, lowpass
from tremorsim.metrics import bp_sections
from tremorsim.wflc import WFLC

FS = C.FS


def db(x):
    return 20 * math.log10(x)


def run_wflc(sig, n, amp=5.0, mu0=C.MU0):
    w = WFLC(FS, mu0, C.MU1, C.F_INIT, C.BP_LO, C.BP_HI)
    for k in range(n):
        w.update(amp * math.sin(sig(k / FS)))
    return w


class BiquadTest(unittest.TestCase):
    def test_highpass_coefficients(self):
        # Hand values: w = 2 pi 3/200, alpha = sin w / (2 Q), divided by a0 = 1 + alpha.
        want = (0.935526, -1.871052, 0.935526, -1.866891, 0.875213)
        for g, w in zip(highpass(3.0, FS, 0.7071), want):
            self.assertAlmostEqual(g, w, places=5)

    def test_lowpass_coefficients(self):
        want = (0.027860, 0.055719, 0.027860, -1.475478, 0.586916)
        for g, w in zip(lowpass(12.0, FS, 0.7071), want):
            self.assertAlmostEqual(g, w, places=5)

    def test_bandpass_gain_6hz(self):
        self.assertGreaterEqual(db(chain_response(bp_sections(FS), 6.0, FS)[0]), -1.0)

    def test_bandpass_gain_0p3hz(self):
        self.assertLessEqual(db(chain_response(bp_sections(FS), 0.3, FS)[0]), -30.0)

    def test_response_matches_sine_measurement(self):
        sec = bp_sections(FS)
        for f in (4.0, 6.0, 9.0):
            ch = Chain(sec)
            i = q = 0.0
            n = 0
            for k in range(4000):
                y = ch.step(math.sin(2 * math.pi * f * k / FS))
                if k >= 2000:
                    i += y * math.sin(2 * math.pi * f * k / FS)
                    q += y * math.cos(2 * math.pi * f * k / FS)
                    n += 1
            mag, ph = chain_response(sec, f, FS)
            self.assertAlmostEqual(db(2 * math.hypot(i, q) / n), db(mag), delta=0.2)
            err = math.degrees(math.atan2(q, i) - ph)
            self.assertLess(abs((err + 180) % 360 - 180), 3.0)

    def test_direct_form_one_impulse(self):
        co = lowpass(12.0, FS, 0.7071)
        ch = Chain([co])
        y = [ch.step(1.0 if k == 0 else 0.0) for k in range(3)]
        b0, b1, b2, a1, a2 = co
        self.assertAlmostEqual(y[0], b0)
        self.assertAlmostEqual(y[1], b1 - a1 * b0)
        self.assertAlmostEqual(y[2], b2 - a1 * y[1] - a2 * y[0])


class AttitudeTest(unittest.TestCase):
    def test_constant_angle_settles(self):
        cf = Complementary(C.ALPHA, FS)
        cf.update(0.0, 0.0)
        for _ in range(1000):
            est = cf.update(0.0, 10.0)
        self.assertAlmostEqual(est, 10.0, places=3)

    def test_gyro_bias_error(self):
        cf = Complementary(C.ALPHA, FS)
        for _ in range(10 * FS):
            est = cf.update(5.0, 0.0)
        self.assertLess(abs(est), 2.0)

    def test_alpha_edges(self):
        zero, one = Complementary(0.0, FS), Complementary(1.0, FS)
        zero.update(0.0, 1.0)
        one.update(0.0, 1.0)
        self.assertEqual(zero.update(50.0, 3.0), 3.0)  # accelerometer only
        self.assertAlmostEqual(one.update(50.0, 3.0), 1.25)  # gyro only: 1 + 50/200

    def test_noise_reduction(self):
        rnd = random.Random(3)
        cf = Complementary(C.ALPHA, FS)
        raw, est = [], []
        for k in range(4000):
            th = 10 * math.sin(2 * math.pi * 0.5 * k / FS)
            rate = 10 * 2 * math.pi * 0.5 * math.cos(2 * math.pi * 0.5 * k / FS)
            acc = th + rnd.gauss(0, 0.5)
            raw.append(acc - th)
            est.append(cf.update(rate + rnd.gauss(0, 0.05), acc) - th)
        rms = lambda xs: math.sqrt(sum(x * x for x in xs[400:]) / len(xs[400:]))
        self.assertLess(rms(est), rms(raw) / 2)


class WFLCTest(unittest.TestCase):
    def test_converges_to_6hz(self):
        w = run_wflc(lambda t: 2 * math.pi * 6 * t, 5 * FS)
        self.assertAlmostEqual(w.f_hat(), 6.0, delta=0.3)

    def test_amplitude(self):
        w = run_wflc(lambda t: 2 * math.pi * 6 * t, 10 * FS)
        self.assertAlmostEqual(w.amplitude(), 5.0, delta=0.5)

    def test_tracks_drift(self):
        # 5 to 8 Hz over 20 s: phase = 2 pi (5 t + 0.075 t^2). The WFLC starts at F_INIT = 8 Hz.
        sig = lambda t: 2 * math.pi * (5 * t + 0.075 * t * t)
        w = WFLC(FS, C.MU0, C.MU1, C.F_INIT, C.BP_LO, C.BP_HI, C.P_REF, C.P_ALPHA, C.P_FLOOR)
        for k in range(20 * FS):
            t = k / FS
            w.update(4 * math.sin(sig(t)))
            if t >= 3.0:
                self.assertLess(abs(w.f_hat() - (5 + 0.15 * t)), 0.5, "t=%.2f" % t)

    def test_frequency_clamp(self):
        w = run_wflc(lambda t: 2 * math.pi * 20 * t, 4000, mu0=2e-3)
        self.assertGreaterEqual(w.f_hat(), C.BP_LO - 1e-9)
        self.assertLessEqual(w.f_hat(), C.BP_HI + 1e-9)
        w.w0 = 10.0
        w.update(1.0)
        self.assertAlmostEqual(w.f_hat(), C.BP_HI)

    def test_zero_input(self):
        w = run_wflc(lambda t: 0.0, 1000, amp=0.0)
        self.assertEqual((w.W1, w.W2), (0.0, 0.0))

    def test_phase_bounded(self):
        w = run_wflc(lambda t: 2 * math.pi * 6 * t, 20 * FS)
        self.assertTrue(0.0 <= w.p < 2 * math.pi)

    def test_one_step_by_hand(self):
        w = WFLC(200, 2e-5, 0.01, 8.0, 3.0, 12.0)
        w.W1, w.W2 = 1.0, 0.5
        y = w.update(2.0)
        # p = 2 pi 8/200 = 0.251327; sin p = 0.248690, cos p = 0.968583
        self.assertAlmostEqual(w.p, 0.251327, places=6)
        self.assertAlmostEqual(y, 0.732981, places=6)  # 0.248690 + 0.5 * 0.968583
        # P = 0.995 * 1 + 0.005 * 2^2 = 1.015; mu0_k = 2e-5 * 12.5 / 1.015 = 2.463054e-4
        self.assertAlmostEqual(w.pw, 1.015, places=9)
        self.assertAlmostEqual(w.w0, 0.251854, places=6)  # + 2 * 2.463054e-4 * 1.267019 * 0.844238
        self.assertAlmostEqual(w.W1, 1.006302, places=6)  # + 0.02 * 1.267019 * 0.248690
        self.assertAlmostEqual(w.W2, 0.524544, places=6)  # + 0.02 * 1.267019 * 0.968583


    def test_power_estimate(self):
        w = run_wflc(lambda t: 2 * math.pi * 6 * t, 5 * FS, amp=2.0)
        self.assertAlmostEqual(w.pw, 2.0, delta=0.2)  # mean of s^2 = A^2 / 2

    def test_power_floor(self):
        # Zero input: P decays to the floor, so the step can grow at most p_ref / p_floor times.
        w = WFLC(FS, 1e-5, C.MU1, 6.0, C.BP_LO, C.BP_HI, C.P_REF, C.P_ALPHA, C.P_FLOOR)
        for _ in range(4000):
            w.update(0.0)
        self.assertLess(w.pw, C.P_FLOOR)
        w.W1, w.W2, w.p = 1.0, 0.0, -w.w0  # next phase is 0, so the bracket term is 1
        w0 = w.w0
        w.update(1.0)
        self.assertLess(w.pw, C.P_FLOOR)  # still under the floor after one sample of 1.0
        mu = 1e-5 * C.P_REF / C.P_FLOOR
        self.assertAlmostEqual(w.w0 - w0, 2 * mu * 1.0 * 1.0, places=9)  # e = 1, bracket = 1

    def test_weak_12hz_pull_in(self):
        # 2 deg at 12 Hz is about 1.4 deg after the band-pass: lock from 8 Hz within 10 s.
        w = run_wflc(lambda t: 2 * math.pi * 11.9 * t, 10 * FS, amp=1.4)
        self.assertAlmostEqual(w.f_hat(), 11.9, delta=0.3)


class CompensationTest(unittest.TestCase):
    def test_advance_is_sum_of_parts(self):
        mag, ph = chain_response(bp_sections(FS), 6.0, FS)
        d = predict.total_delay(C.SERVO_DEAD, C.SERVO_HZ, C.FS)
        lag = math.atan(2 * math.pi * 6 * C.SERVO_TAU)
        adv, _ = predict.compensation(6.0, mag, ph, C)
        self.assertAlmostEqual(adv, -ph + lag + 2 * math.pi * 6 * d)

    def test_gain_cap(self):
        _, g = predict.compensation(12.0, 0.1, 0.0, C)
        self.assertEqual(g, C.GAIN_CAP)
        _, g = predict.compensation(6.0, 1.0, 0.0, C)
        self.assertAlmostEqual(g, math.sqrt(1 + (2 * math.pi * 6 * C.SERVO_TAU) ** 2))

    def test_delay_formula(self):
        self.assertAlmostEqual(predict.total_delay(0.005, 50, 200), 0.005 + 0.01 + 0.005)

    def test_mode_off(self):
        self.assertEqual(predict.command(3.0, 4.0, 1.0, 0.5, 1.5, 30, "off"), 0.0)

    def test_command_clip(self):
        self.assertEqual(predict.command(40.0, 0.0, math.pi / 2, 0.0, 2.0, 30, "cancel"), -30.0)
        self.assertAlmostEqual(predict.command(3.0, 4.0, 0.0, 0.0, 1.0, 30, "cancel"), -4.0)


if __name__ == "__main__":
    unittest.main()

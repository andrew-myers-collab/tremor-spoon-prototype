import unittest

from tremorsim.servo import Servo


class ServoTest(unittest.TestCase):
    def test_hold_at_50hz(self):
        s = Servo()
        s.step(1.0)
        for _ in range(19):
            s.step(5.0)
            self.assertEqual(s.held, 1.0)
        s.step(5.0)  # step 20 = 20 ms
        self.assertEqual(s.held, 5.0)

    def test_dead_time(self):
        s = Servo(dead=0.005)
        for _ in range(5):
            s.step(5.0)
        self.assertEqual(s.y, 0.0)
        s.step(5.0)
        self.assertGreater(s.y, 0.0)

    def test_lag_63_percent_at_tau(self):
        s = Servo(dead=0.0)
        for _ in range(20):  # 20 ms = tau
            s.step(5.0)
        self.assertAlmostEqual(s.y / 5.0, 0.632, delta=0.005)
        self.assertEqual(s.sat, 0)

    def test_rate_limit(self):
        s = Servo(dead=0.0)
        for _ in range(10):
            s.step(20.0)
        self.assertAlmostEqual(s.y, 4.0)  # 400 deg/s for 10 ms
        self.assertEqual(s.sat, 10)

    def test_range_limit(self):
        s = Servo(dead=0.0)
        for _ in range(500):
            s.step(50.0)
        self.assertEqual(s.y, 30.0)
        self.assertGreater(s.sat, 0)

    def test_quantization(self):
        s = Servo()
        for y, want in ((1.3, 1.5), (1.2, 1.0), (-0.74, -0.5), (0.1, 0.0)):
            s.y = y
            self.assertEqual(s.output(), want)


if __name__ == "__main__":
    unittest.main()

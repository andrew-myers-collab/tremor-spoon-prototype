> **WARNING:** This is a hobby prototype, not a medical device. Moving parts can pinch fingers and can
push a spoon against teeth or lips. Bench-test it on a fixture, not in a mouth. Do not use it for eating,
and never for a person who has trouble swallowing. Ask a clinician about tremor and eating aids.

# tremor-spoon-prototype

[![ci](https://github.com/andrew-myers-collab/tremor-spoon-prototype/actions/workflows/ci.yml/badge.svg)](https://github.com/andrew-myers-collab/tremor-spoon-prototype/actions/workflows/ci.yml)

## Problem

Hand tremor makes it hard to keep food on a spoon. Active stabilizing spoons exist, but they cost a lot
and their control code is closed. `tremorsim` is an open prototype of the control loop: attitude
estimate, tremor band filter, adaptive tremor model, and a latency-compensated servo command. The loop
is proven in simulation only. The same core files run on a CircuitPython board that drives two hobby
servos (pitch and roll) for bench tests. It makes no health claim of any kind.

## Control loop

```
 handle angle theta_h (1000 Hz plant)
        |
   IMU model: gyro rate + bias + noise, accel angle + noise   (200 Hz)
        |
   complementary filter -> est
        |
   band-pass 3..12 Hz (HP then LP biquad) -> s
        |
   WFLC (one harmonic) -> f_hat, W1, W2, phase p
        |
   compensation at f_hat: advance + gain -> servo_cmd = -predicted tremor
        |
   servo model: 50 Hz hold, dead time, lag, rate, range, 0.5 deg steps -> servo angle
        |
   spoon angle theta_s = theta_h + servo angle
```

Equations (degrees, deg/s, seconds; FS = 200 Hz):

1. IMU: `gyro = d(theta_h)/dt + bias + N(0, 0.05)`; `acc = theta_h + N(0, 0.5)`.
2. Complementary filter: `est_k = ALPHA (est_(k-1) + gyro_k / FS) + (1 - ALPHA) acc_k`, ALPHA = 0.98.
3. Band-pass: 2nd-order high-pass at 3 Hz, then 2nd-order low-pass at 12 Hz, Q = 0.7071, RBJ cookbook
   formulas, direct form I. `s_k = bandpass(est_k)`.
4. WFLC: `p_k = p_(k-1) + w0_k`; `x = (sin p_k, cos p_k)`; `y_k = W1 sin p_k + W2 cos p_k`;
   `e_k = s_k - y_k`; `P_k = (1 - P_ALPHA) P_(k-1) + P_ALPHA s_k^2` with `P_0 = 1`;
   `mu0_k = MU0 P_REF / max(P_k, P_FLOOR)`; `w0_(k+1) = w0_k + 2 mu0_k e_k (W1 cos p_k - W2 sin p_k)`;
   `W_(k+1) = W_k + 2 MU1 e_k x`. w0 is clamped to `2 pi [3, 12] / FS`, starts at `2 pi 8 / FS`, W = 0.
   `f_hat = w0 FS / (2 pi)`. MU0 = 2e-5, MU1 = 0.01, P_REF = 12.5 deg^2, P_ALPHA = 0.005,
   P_FLOOR = 0.05 deg^2. See "Change to rule 4".
5. Compensation at f_hat: `H_bp` = complex gain of both biquads at `z = e^(j 2 pi f_hat / FS)`;
   `H_s = 1 / (1 + j 2 pi f_hat SERVO_TAU) * e^(-j 2 pi f_hat D)`, `D = SERVO_DEAD + 0.5 / SERVO_HZ + 1 / FS`.
   `advance = -arg(H_bp) - arg(H_s)`; `g = min(2.0, 1 / (|H_bp| |H_s|))`.
6. Command: `A = sqrt(W1^2 + W2^2)`, `phi = atan2(W2, W1)`;
   `servo_cmd = -g A sin(p_k + phi + advance)`, clipped to +/- 30 deg. Mode `off`: 0.
7. Servo: command sampled every 20 ms and held; dead time 5 ms; first-order lag tau = 20 ms; rate limit
   400 deg/s; range +/- 30 deg; output in 0.5 deg steps. `sat` counts plant steps with the rate or range
   limit active.
8. `theta_s = theta_h + servo angle`.
9. Metrics over [5, 20] s: `TR = 20 log10(RMS(BPz(theta_s)) / RMS(BPz(theta_h)))`, where BPz is a
   zero-phase forward-backward run of the rule 3 band-pass. `vol_err` = RMS of a 1 Hz forward-backward
   low-pass of `theta_s - theta_h`.

## Quick start

Python 3.12 or later, standard library only.

```
python -m tremorsim demo                      # every scenario against its limit
python -m tremorsim simulate tremor_6hz       # one scenario
python -m tremorsim simulate --all --format json
python -m tremorsim simulate tremor_6hz --csv out.csv   # t_s,handle_deg,spoon_deg,servo_cmd_deg,f_hat_hz at 200 Hz
python -m tremorsim sweep --amp 5             # TR at 3, 4, ..., 12 Hz
python -m tremorsim scenarios                 # names, content, limits
python -m unittest discover -s tests -t .
```

Exit codes: `simulate` and `sweep` give 0 when they ran and 2 for an unknown scenario or a usage error.
`demo` gives 0 when all scenarios meet their limits and 1 when any scenario fails.

## Sample output

Real output of `python -m tremorsim demo` (exit code 0):

```
tremor_4hz  mode=cancel  TR=-21.5 dB  vol_err=0.04 deg  f_hat=4.00 Hz  sat=0  PASS (limit -6.0 dB, vol_err 1.0 deg)
tremor_6hz  mode=cancel  TR=-18.9 dB  vol_err=0.05 deg  f_hat=6.00 Hz  sat=0  PASS (limit -6.0 dB, vol_err 1.0 deg)
tremor_9hz  mode=cancel  TR=-15.2 dB  vol_err=0.04 deg  f_hat=9.00 Hz  sat=0  PASS (limit -6.0 dB)
tremor_12hz  mode=cancel  TR=-4.1 dB  vol_err=0.04 deg  f_hat=12.00 Hz  sat=0  PASS (limit -3.0 dB)
freq_drift  mode=cancel  TR=-21.3 dB  vol_err=0.05 deg  f_hat=7.98 Hz  sat=0  PASS (limit -4.0 dB)
amp_mod  mode=cancel  TR=-11.6 dB  vol_err=0.04 deg  f_hat=5.99 Hz  sat=54  PASS (limit -6.0 dB)
gyro_bias  mode=cancel  TR=-18.9 dB  vol_err=0.05 deg  f_hat=6.00 Hz  sat=0  PASS (limit -6.0 dB)
voluntary_only  mode=cancel  TR=0.0 dB  vol_err=0.00 deg  f_hat=3.00 Hz  sat=0  PASS (limit vol_err 1.0 deg, servo RMS 1.0 deg)
large_tremor  mode=cancel  TR=-5.2 dB  vol_err=0.26 deg  f_hat=6.00 Hz  sat=15441  PASS (limit 0.0 dB, sat > 0)
off_mode  mode=off  TR=0.0 dB  vol_err=0.00 deg  f_hat=6.00 Hz  sat=0  PASS (limit |TR| <= 0.2 dB)
10 scenario(s): 10 PASS, 0 FAIL
Simulation only. A real spoon, servo, and hand will differ.
```

## Results

Real TR per scenario (20 s each, voluntary 0.3 Hz 15 deg and gyro bias 0.5 deg/s unless noted):

| Scenario | Tremor | Limit | TR (dB) | Result |
|---|---|---|---|---|
| tremor_4hz | 4 Hz, 5 deg | TR <= -6 dB, vol_err <= 1 deg | -21.5 | PASS |
| tremor_6hz | 6 Hz, 5 deg | TR <= -6 dB, vol_err <= 1 deg | -18.9 | PASS |
| tremor_9hz | 9 Hz, 3 deg | TR <= -6 dB | -15.2 | PASS |
| tremor_12hz | 12 Hz, 2 deg | TR <= -3 dB | -4.1 | PASS |
| freq_drift | 5 to 8 Hz, 4 deg | TR <= -4 dB | -21.3 | PASS |
| amp_mod | 6 Hz, 2 to 8 deg at 0.2 Hz | TR <= -6 dB | -11.6 | PASS |
| gyro_bias | 6 Hz, 5 deg, bias 5 deg/s | TR <= -6 dB | -18.9 | PASS |
| voluntary_only | none; voluntary 0.5 Hz 20 deg | vol_err <= 1 deg, servo RMS <= 1 deg | 0.0 | PASS |
| large_tremor | 6 Hz, 25 deg | sat > 0, TR <= 0 dB | -5.2 | PASS |
| off_mode | 6 Hz, 5 deg, mode off | TR within 0 +/- 0.2 dB | 0.0 | PASS |

Real output of `python -m tremorsim sweep` (5 deg tremor, 20 s each):

```
freq_hz  amp_deg  TR_dB   f_hat_hz  sat
      3        5    -6.6      3.00  0
      4        5   -21.6      4.01  0
      5        5   -20.7      5.00  0
      6        5   -18.9      6.00  0
      7        5   -17.6      7.00  0
      8        5   -16.3      8.00  0
      9        5   -15.3      9.00  384
     10        5   -14.8     10.00  1222
     11        5   -11.8     11.00  823
     12        5    -5.5     12.00  356
```

## Change to rule 4

The first build used the WFLC exactly as the spec gave it, with a fixed MU0. With MU0 = 2e-5 (the top
of the allowed range), 2 of 10 scenarios failed: tremor_4hz gave TR = -4.3 dB (limit -6 dB) and
tremor_12hz gave TR = 0.0 dB (limit -3 dB). The fixed-step frequency update scales with the square of
the signal amplitude. At 4 Hz the WFLC locked only after about 9.5 s. At 12 Hz with 2 deg (1.4 deg after
the band-pass), f_hat moved only from 8.0 to 8.3 Hz in 20 s, so the servo did not move.

The project owner accepted this change: the frequency step is now divided by a running power estimate of s
(equation 4). A weak signal gets a proportionally larger step, so the pull-in time depends much less on
the tremor amplitude. P_FLOOR keeps the step bounded when s is near zero. With this change, all 10
scenarios pass. The pass limits did not change.

## Servo model and why latency matters

At 6 Hz the servo path lags by 80.2 deg: 37.0 deg from the 20 ms first-order lag and 43.2 deg from the
20 ms total delay D (5 ms dead time, 10 ms mean hold delay at 50 Hz, 5 ms controller sample). The
band-pass adds +0.3 deg. The servo path gain is 0.80, so the command gain is 1.33. If the loop sent the
plain negated tremor with no advance and no gain, the 80 deg error would give TR = +1.1 dB: the spoon
would move more than the handle. A residual phase error of 10, 20 or 30 deg alone limits TR to about
-15, -9 or -6 dB. That is why the command is advanced by the full modeled lag and delay.

## Firmware and wiring

`firmware/code.py` runs on CircuitPython 9 or later. Copy `code.py`, `imu.py`, and a `tremorsim/` folder
with `__init__.py`, `config.py`, `biquad.py`, `attitude.py`, `wflc.py`, and `predict.py` to the board.
The core files import only `math`, and a test checks this.

- IMU: any 6-axis IMU on I2C (SDA, SCL), read at 200 Hz. Set the register constants in
  `firmware/imu.py` from the data sheet. Until you set them, the firmware prints
  `CONFIG: set IMU constants from the data sheet` and keeps both servos centered.
- Servos: two hobby servos on pins D5 (pitch) and D6 (roll), `pwmio` at 50 Hz, 1500 us center,
  1000 to 2000 us = -45 to +45 deg, software limit +/- 30 deg.
- Button on D9 to ground toggles cancel and off.
- Power: a 2-cell battery pack. Power the servos from their own regulator, not from the board.
  Connect all grounds together. Divide the pack voltage into pin A2 (divider ratio 3). Under 6.0 V
  the firmware centers the servos.
- The loop runs every 5 ms and prints `OVERRUN` when one loop is late.
- Use battery power only. Do not connect any part of the build to mains power.

## Human verification status

Nothing in this list is done yet. The repository stays private until a person completes it.

- [ ] Set the IMU constants; confirm angle and rate signs match the servo directions on a fixture.
- [ ] Measure the real servo: step response tau, dead time, rate; update SERVO_* and re-run the demo.
- [ ] Shaker-table or hand-held fixture test at 4, 6, 9 Hz; measure spoon tip motion with a second IMU
      or video; compare with the simulated TR.
- [ ] Firmware loop: no `OVERRUN` at 200 Hz for 10 min on the chosen board.
- [ ] Pinch points guarded; spoon end detaches under a light pull; servo stall does not overheat.
- [ ] Battery: runtime and the low-battery center behavior.

## Design notes

- Simulation runs the plant and servo at 1000 Hz, the controller at 200 Hz, and the servo command at 50 Hz.
  The servo samples the command of the previous controller tick, which is the `1 / FS` term in D.
- The gyro model uses a one-step backward difference of the handle angle as the true rate.
- `amp_mod` stores its amplitude curve `5 + 3 sin(2 pi 0.2 t)` as knots every 0.1 s.
- MU0: the spec starts at 5e-6. With 5e-6 and no power scaling, only 4 of 10 scenarios passed, because
  the WFLC took about 10 s to lock at 6 Hz. MU0 is 2e-5, the top of the allowed range [1e-6, 2e-5].
  P_REF = 12.5 deg^2 is the power of a 5 deg sine, so a 5 deg tremor gets the step MU0.
- The metrics pad each signal with a 1 s odd reflection before the forward-backward filter.

## Limits

- The power scaling makes the frequency step large when s is small. P_FLOOR limits the step to
  250 MU0. With no tremor (voluntary_only), f_hat moves to the 3 Hz clamp, but the command stays under
  the servo step.
- One axis is simulated at a time. The plant is synthetic; no real IMU data is used.
- The servo model is open loop with no load, no gear backlash, and no supply sag.
- The firmware has not run on hardware. Pin names, the IMU, and the servo signs are not verified.
- No mechanical design, CAD, or material choice is included. No food-contact claim is made.

## References

1. Riviere, Rader, Thakor, "Adaptive canceling of physiological tremor for improved precision in
   microsurgery", IEEE Trans. Biomed. Eng. 45(7), 1998, pp. 839-846: the WFLC equations.
   (Citation confirmed 2026-12-03. The equations were not compared with the paper.)
2. W3C Audio EQ Cookbook (Working Group Note, 8 June 2021): biquad formulas.
3. Bhatia et al., "Consensus Statement on the classification of tremors", Movement Disorders 33(1), 2018:
   pp. 75-87: the 3 to 12 Hz tremor band.
   (Citation confirmed 2026-12-03. The band was not compared with the paper.)

All data is synthetic. No real person, patient, or motion recording is used.

## License

MIT. See `LICENSE`.

"""Synthetic test scenarios (simulation only). All motion is made up."""
import math

DURATION = 20.0
VOL = (0.3, 15.0)
BIAS = 0.5


def _steady(freq, amp):
    return [(0.0, freq, amp), (DURATION, freq, amp)]


def _scn(name, tremor, limit_db=None, vol_limit_deg=None, voluntary=VOL, bias=BIAS, seed=1, **extra):
    s = {"name": name, "tremor": tremor, "voluntary": voluntary, "gyro_bias_dps": bias,
         "seed": seed, "limit_db": limit_db, "vol_limit_deg": vol_limit_deg, "mode": "cancel",
         "servo_rms_limit": None, "need_sat": False, "tr_abs_db": None}
    s.update(extra)
    return s


# amp_mod: 6 Hz, amplitude 5 + 3 sin(2 pi 0.2 t) (2 to 8 deg), as knots every 0.1 s.
_AMP_MOD = [(k * 0.1, 6.0, 5 + 3 * math.sin(2 * math.pi * 0.2 * k * 0.1)) for k in range(201)]

SCENARIOS = [
    _scn("tremor_4hz", _steady(4, 5), -6.0, 1.0, seed=11),
    _scn("tremor_6hz", _steady(6, 5), -6.0, 1.0, seed=12),
    _scn("tremor_9hz", _steady(9, 3), -6.0, seed=13),
    _scn("tremor_12hz", _steady(12, 2), -3.0, seed=14),
    _scn("freq_drift", [(0.0, 5, 4), (DURATION, 8, 4)], -4.0, seed=15),
    _scn("amp_mod", _AMP_MOD, -6.0, seed=16),
    _scn("gyro_bias", _steady(6, 5), -6.0, bias=5.0, seed=17),
    _scn("voluntary_only", [], None, 1.0, voluntary=(0.5, 20.0), seed=18, servo_rms_limit=1.0),
    _scn("large_tremor", _steady(6, 25), 0.0, seed=19, need_sat=True),
    _scn("off_mode", _steady(6, 5), None, seed=20, mode="off", tr_abs_db=0.2),
]

BY_NAME = {s["name"]: s for s in SCENARIOS}


def sweep_scenario(freq, amp):
    return _scn("sweep_%dhz" % freq, _steady(freq, amp), seed=100 + freq)


def interp(knots, t):
    """Return (freq, amp) at time t from linearly interpolated knots."""
    if not knots:
        return 0.0, 0.0
    if t <= knots[0][0]:
        return knots[0][1], knots[0][2]
    for (t0, f0, a0), (t1, f1, a1) in zip(knots, knots[1:]):
        if t <= t1:
            r = (t - t0) / (t1 - t0)
            return f0 + r * (f1 - f0), a0 + r * (a1 - a0)
    return knots[-1][1], knots[-1][2]


def limit_text(s):
    parts = []
    if s["limit_db"] is not None:
        parts.append("%.1f dB" % s["limit_db"])
    if s["tr_abs_db"] is not None:
        parts.append("|TR| <= %.1f dB" % s["tr_abs_db"])
    if s["vol_limit_deg"] is not None:
        parts.append("vol_err %.1f deg" % s["vol_limit_deg"])
    if s["servo_rms_limit"] is not None:
        parts.append("servo RMS %.1f deg" % s["servo_rms_limit"])
    if s["need_sat"]:
        parts.append("sat > 0")
    return ", ".join(parts)

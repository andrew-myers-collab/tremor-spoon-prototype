"""Zero-phase filters and scenario metrics (simulation only)."""
import math

from . import config as C
from .biquad import Chain, bandpass_sections, lowpass

PAD = 200  # samples of odd reflection at each end before filtering


def filtfilt(sections, xs):
    """Forward-backward run of biquads in series, with odd-reflection padding."""
    n = min(PAD, len(xs) - 1)
    head = [2 * xs[0] - xs[k] for k in range(n, 0, -1)]
    tail = [2 * xs[-1] - xs[-1 - k] for k in range(1, n + 1)]
    ys = head + list(xs) + tail
    for _ in range(2):
        ch = Chain(sections)
        ys = [ch.step(x) for x in reversed(ys)]
    return ys[n:n + len(xs)]


def rms(xs):
    return math.sqrt(sum(x * x for x in xs) / len(xs)) if xs else 0.0


def bp_sections(fs):
    return bandpass_sections(fs, C.BP_LO, C.BP_HI, C.BP_Q)


def compute(t, handle, spoon, servo, fs, t0=5.0, t1=20.0):
    """Return (tr_db, vol_err_deg, servo_rms_deg) over [t0, t1]."""
    idx = [k for k, tk in enumerate(t) if t0 <= tk <= t1]
    sec = bp_sections(fs)
    bh, bs = filtfilt(sec, handle), filtfilt(sec, spoon)
    num, den = rms([bs[k] for k in idx]), rms([bh[k] for k in idx])
    tr = 20 * math.log10(max(num, 1e-12) / max(den, 1e-12))
    diff = [s - h for s, h in zip(spoon, handle)]
    lp = filtfilt([lowpass(1.0, fs, C.BP_Q)], diff)
    return tr, rms([lp[k] for k in idx]), rms([servo[k] for k in idx])

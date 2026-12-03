"""Closed simulation loop: handle -> IMU -> canceller -> servo -> spoon."""
from . import config as C
from .attitude import Complementary
from .biquad import Chain, chain_response
from .metrics import bp_sections, compute
from .plant import IMU, Handle
from .predict import Canceller
from .scenarios import DURATION
from .servo import Servo
from .wflc import WFLC


def make_canceller(cfg=C):
    sec = bp_sections(cfg.FS)
    return Canceller(cfg, Complementary(cfg.ALPHA, cfg.FS), Chain(sec),
                     WFLC(cfg.FS, cfg.MU0, cfg.MU1, cfg.F_INIT, cfg.BP_LO, cfg.BP_HI,
                          cfg.P_REF, cfg.P_ALPHA, cfg.P_FLOOR),
                     lambda f: chain_response(sec, f, cfg.FS))


def run(scn, mode=None, seed=None):
    """Run one scenario. Return a result dict with metrics and 200 Hz traces."""
    mode = mode or scn["mode"]
    seed = scn["seed"] if seed is None else seed
    handle = Handle(scn, C.PLANT_HZ)
    imu = IMU(scn["gyro_bias_dps"], seed)
    canc = make_canceller()
    canc.mode = mode
    servo = Servo()
    ratio = C.PLANT_HZ // C.FS
    cmd = 0.0
    tr = {"t_s": [], "handle_deg": [], "spoon_deg": [], "servo_cmd_deg": [], "f_hat_hz": [], "servo": []}
    for i in range(int(DURATION * C.PLANT_HZ) + 1):
        th = handle.step(i)
        out = servo.step(cmd)  # servo sees the command from the last tick (1 / FS late)
        if i % ratio == 0:
            cmd = canc.step(*imu.read(th, handle.rate()))
            for key, val in (("t_s", handle.t), ("handle_deg", th), ("spoon_deg", th + out),
                             ("servo_cmd_deg", cmd), ("f_hat_hz", canc.wflc.f_hat()), ("servo", out)):
                tr[key].append(val)
    tr_db, vol_err, servo_rms = compute(tr["t_s"], tr["handle_deg"], tr["spoon_deg"], tr["servo"], C.FS)
    res = {"name": scn["name"], "mode": mode, "tr_db": round(tr_db, 2), "vol_err_deg": round(vol_err, 3),
           "f_hat_hz": round(canc.wflc.f_hat(), 2), "sat_count": servo.sat, "limit": scn["limit_db"],
           "servo_rms_deg": servo_rms}
    res["pass"] = passes(scn, res, mode)
    res["trace"] = tr
    return res


def passes(scn, r, mode):
    if mode != scn["mode"]:
        return None  # limits apply only in the scenario's own mode
    ok = True
    if scn["limit_db"] is not None:
        ok &= r["tr_db"] <= scn["limit_db"]
    if scn["tr_abs_db"] is not None:
        ok &= abs(r["tr_db"]) <= scn["tr_abs_db"]
    if scn["vol_limit_deg"] is not None:
        ok &= r["vol_err_deg"] <= scn["vol_limit_deg"]
    if scn["servo_rms_limit"] is not None:
        ok &= r["servo_rms_deg"] <= scn["servo_rms_limit"]
    if scn["need_sat"]:
        ok &= r["sat_count"] > 0
    return bool(ok)

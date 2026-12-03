"""Command line: simulate, scenarios, sweep, demo."""
import argparse
import csv
import json
import sys

from . import sim
from .scenarios import BY_NAME, SCENARIOS, limit_text, sweep_scenario

CSV_COLS = ["t_s", "handle_deg", "spoon_deg", "servo_cmd_deg", "f_hat_hz"]
NOTE = "Simulation only. A real spoon, servo, and hand will differ."


def line(r):
    status = {True: "PASS", False: "FAIL", None: "N/A"}[r["pass"]]
    return "%s  mode=%s  TR=%.1f dB  vol_err=%.2f deg  f_hat=%.2f Hz  sat=%d  %s (limit %s)" % (
        r["name"], r["mode"], r["tr_db"], r["vol_err_deg"], r["f_hat_hz"], r["sat_count"], status,
        limit_text(BY_NAME[r["name"]]))


def public(r):
    return {k: r[k] for k in ("name", "mode", "tr_db", "vol_err_deg", "f_hat_hz", "sat_count", "limit", "pass")}


def cmd_simulate(a):
    if a.all == bool(a.name):
        return usage("give one scenario NAME or --all")
    if a.name and a.name not in BY_NAME:
        return usage("unknown scenario: %s (see 'scenarios')" % a.name)
    if a.all and a.csv:
        return usage("--csv needs one scenario NAME")
    names = [s["name"] for s in SCENARIOS] if a.all else [a.name]
    results = [sim.run(BY_NAME[n], mode=a.mode, seed=a.seed) for n in names]
    if a.csv:
        tr = results[0]["trace"]
        with open(a.csv, "w", newline="") as f:
            w = csv.writer(f)
            w.writerow(CSV_COLS)
            for row in zip(*(tr[c] for c in CSV_COLS)):
                w.writerow(["%.4f" % v for v in row])
    if a.format == "json":
        print(json.dumps({"scenarios": [public(r) for r in results]}))
    else:
        for r in results:
            print(line(r))
    return 0


def cmd_scenarios(_a):
    for s in SCENARIOS:
        k = s["tremor"]
        span = lambda i: "%g" % round(k[0][i], 1) if len({round(x[i], 1) for x in k}) == 1 else \
            "%g to %g" % (round(min(x[i] for x in k), 1), round(max(x[i] for x in k), 1))
        trem = "none" if not k else "%s Hz, %s deg" % (span(1), span(2))
        print("%-15s tremor=%s  voluntary=%g Hz %g deg  bias=%g dps  mode=%s  limit: %s" % (
            s["name"], trem, s["voluntary"][0], s["voluntary"][1], s["gyro_bias_dps"], s["mode"],
            limit_text(s)))
    return 0


def sweep_rows(amp):
    return [sim.run(sweep_scenario(f, amp)) for f in range(3, 13)]


def cmd_sweep(a):
    print("freq_hz  amp_deg  TR_dB   f_hat_hz  sat")
    for f, r in zip(range(3, 13), sweep_rows(a.amp)):
        print("%7d  %7g  %6.1f  %8.2f  %d" % (f, a.amp, r["tr_db"], r["f_hat_hz"], r["sat_count"]))
    return 0


def cmd_demo(_a):
    results = [sim.run(s) for s in SCENARIOS]
    for r in results:
        print(line(r))
    npass = sum(1 for r in results if r["pass"])
    print("%d scenario(s): %d PASS, %d FAIL" % (len(results), npass, len(results) - npass))
    print(NOTE)
    return 0 if npass == len(results) else 1


def usage(msg):
    print("error: " + msg, file=sys.stderr)
    return 2


def main(argv=None):
    p = argparse.ArgumentParser(prog="tremorsim", description="Tremor-cancel spoon control loop simulation.")
    sub = p.add_subparsers(dest="cmd", required=True)
    s = sub.add_parser("simulate", help="run one scenario or all")
    s.add_argument("name", nargs="?")
    s.add_argument("--all", action="store_true")
    s.add_argument("--mode", choices=["cancel", "off"])
    s.add_argument("--seed", type=int)
    s.add_argument("--format", choices=["text", "json"], default="text")
    s.add_argument("--csv")
    s.set_defaults(fn=cmd_simulate)
    sub.add_parser("scenarios", help="list scenarios").set_defaults(fn=cmd_scenarios)
    w = sub.add_parser("sweep", help="TR at 3 to 12 Hz")
    w.add_argument("--amp", type=float, default=5.0)
    w.set_defaults(fn=cmd_sweep)
    sub.add_parser("demo", help="run every scenario against its limit").set_defaults(fn=cmd_demo)
    a = p.parse_args(argv)  # argparse exits with code 2 on a usage error
    return a.fn(a)

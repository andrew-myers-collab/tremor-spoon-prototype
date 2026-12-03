import contextlib
import csv
import io
import json
import os
import tempfile
import unittest

from tremorsim import cli, sim
from tremorsim.scenarios import BY_NAME, SCENARIOS

RESULTS = {}


def result(name):
    if name not in RESULTS:
        RESULTS[name] = sim.run(BY_NAME[name])
    return RESULTS[name]


def run_cli(*argv):
    out, err = io.StringIO(), io.StringIO()
    with contextlib.redirect_stdout(out), contextlib.redirect_stderr(err):
        try:
            code = cli.main(list(argv))
        except SystemExit as e:  # argparse usage error
            code = e.code
    return code, out.getvalue()


class ScenarioLimitTest(unittest.TestCase):
    """One test per row of the scenario table. Limits come from the spec and do not change."""

    def check(self, name):
        r = result(name)
        self.assertTrue(r["pass"], "%s: TR=%.2f dB vol_err=%.3f sat=%d" % (
            name, r["tr_db"], r["vol_err_deg"], r["sat_count"]))

    def test_tremor_4hz(self):
        self.check("tremor_4hz")

    def test_tremor_6hz(self):
        self.check("tremor_6hz")

    def test_tremor_9hz(self):
        self.check("tremor_9hz")

    def test_tremor_12hz(self):
        self.check("tremor_12hz")

    def test_freq_drift(self):
        self.check("freq_drift")

    def test_amp_mod(self):
        self.check("amp_mod")

    def test_gyro_bias(self):
        self.check("gyro_bias")

    def test_voluntary_only(self):
        self.check("voluntary_only")

    def test_large_tremor(self):
        self.check("large_tremor")
        self.assertLessEqual(result("large_tremor")["tr_db"], 0.0)  # never amplifies

    def test_off_mode(self):
        self.check("off_mode")


class CliTest(unittest.TestCase):
    def test_sweep_rows(self):
        rows = cli.sweep_rows(5.0)
        self.assertEqual(len(rows), 10)
        code, out = run_cli("sweep")
        self.assertEqual(code, 0)
        self.assertEqual(len(out.strip().splitlines()), 11)

    def test_determinism(self):
        a = sim.run(BY_NAME["tremor_6hz"], seed=5)
        b = sim.run(BY_NAME["tremor_6hz"], seed=5)
        self.assertEqual(a["trace"]["spoon_deg"], b["trace"]["spoon_deg"])
        self.assertEqual(a["tr_db"], b["tr_db"])

    def test_exit_codes(self):
        self.assertEqual(run_cli("simulate", "tremor_6hz")[0], 0)
        self.assertEqual(run_cli("simulate", "no_such")[0], 2)
        self.assertEqual(run_cli("simulate")[0], 2)
        self.assertEqual(run_cli("simulate", "tremor_6hz", "--mode", "bad")[0], 2)
        self.assertEqual(run_cli("sweep", "--amp", "x")[0], 2)
        all_pass = all(result(s["name"])["pass"] for s in SCENARIOS)
        self.assertEqual(run_cli("demo")[0], 0 if all_pass else 1)

    def test_json_keys(self):
        code, out = run_cli("simulate", "tremor_6hz", "--format", "json")
        self.assertEqual(code, 0)
        row = json.loads(out)["scenarios"][0]
        self.assertEqual(set(row), {"name", "mode", "tr_db", "vol_err_deg", "f_hat_hz",
                                    "sat_count", "limit", "pass"})

    def test_csv_columns(self):
        with tempfile.TemporaryDirectory() as d:
            path = os.path.join(d, "out.csv")
            self.assertEqual(run_cli("simulate", "tremor_6hz", "--csv", path)[0], 0)
            with open(path, newline="") as f:
                rows = list(csv.reader(f))
        self.assertEqual(rows[0], ["t_s", "handle_deg", "spoon_deg", "servo_cmd_deg", "f_hat_hz"])
        self.assertEqual(len(rows), 1 + 20 * 200 + 1)  # 200 Hz from 0 to 20 s inclusive
        self.assertAlmostEqual(float(rows[2][0]) - float(rows[1][0]), 0.005)

    def test_text_format(self):
        code, out = run_cli("simulate", "tremor_6hz")
        self.assertRegex(out, r"^tremor_6hz  mode=cancel  TR=-?\d+\.\d dB  vol_err=\d+\.\d\d deg  "
                              r"f_hat=\d+\.\d\d Hz  sat=\d+  (PASS|FAIL) \(limit -6\.0 dB")


if __name__ == "__main__":
    unittest.main()

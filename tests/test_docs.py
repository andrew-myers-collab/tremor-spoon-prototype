import ast
import pathlib
import re
import unittest

ROOT = pathlib.Path(__file__).resolve().parent.parent
CORE = ["biquad.py", "attitude.py", "wflc.py", "predict.py", "config.py"]
WARNING = (
    "> **WARNING:** This is a hobby prototype, not a medical device. Moving parts can pinch fingers and can\n"
    "push a spoon against teeth or lips. Bench-test it on a fixture, not in a mouth. Do not use it for eating,\n"
    "and never for a person who has trouble swallowing. Ask a clinician about tremor and eating aids."
)
BANNED = ["medical device", "treats", "therapy", "clinically", "certified", "compliant", "approved",
          "FDA", "guaranteed", "mains wiring"]


def imports(path):
    names = []
    for node in ast.walk(ast.parse(path.read_text(encoding="utf-8"))):
        if isinstance(node, ast.Import):
            names += [a.name for a in node.names]
        elif isinstance(node, ast.ImportFrom):
            names.append("." * node.level + (node.module or ""))
    return names


class PortabilityDocsTest(unittest.TestCase):
    def test_core_imports_only_math(self):
        for name in CORE:
            self.assertTrue(set(imports(ROOT / "tremorsim" / name)) <= {"math"}, name)

    def test_firmware_compiles(self):
        for name in ("code.py", "imu.py"):
            path = ROOT / "firmware" / name
            compile(path.read_text(encoding="utf-8"), str(path), "exec")

    def test_readme_starts_with_warning(self):
        text = (ROOT / "README.md").read_text(encoding="utf-8").replace("\r\n", "\n")
        self.assertTrue(text.startswith(WARNING))

    def test_no_claim_phrase(self):
        files = [ROOT / "README.md"] + sorted((ROOT / "tremorsim").glob("*.py")) + \
            sorted((ROOT / "firmware").glob("*.py"))
        for path in files:
            text = path.read_text(encoding="utf-8").replace("\r\n", "\n").replace(WARNING, "")
            for phrase in BANNED:
                hit = re.search(r"\b%s" % re.escape(phrase), text, re.IGNORECASE)
                self.assertIsNone(hit, "%s: %s" % (path.name, phrase))


if __name__ == "__main__":
    unittest.main()

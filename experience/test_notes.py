"""Check the command-line queries and the checked-in offline page."""
import json
from pathlib import Path
import subprocess
import sys
import tempfile
import unittest

HERE = Path(__file__).resolve().parent
TOOL = HERE.parent / "codex-app-ur10e-lite" / "references" / "experience" / "build.py"


def ids(*options):
    output = subprocess.check_output([sys.executable, TOOL, "--json", *options])
    return [note["id"] for note in json.loads(output)]


class Notes(unittest.TestCase):
    def test_queries(self):
        self.assertEqual(len(ids()), 39)
        self.assertEqual(ids("--find", "RTDE 断帧"), ["01", "G5"])
        self.assertEqual(ids("--id", "p1"), ["P1"])
        self.assertEqual(ids("--stage", "记录与分析"), ["03", "X14"])
        self.assertEqual(ids("--find", "no-such-note"), [])

    def test_page(self):
        with tempfile.TemporaryDirectory() as tmp:
            page = Path(tmp) / "copy.html"
            subprocess.check_call([sys.executable, TOOL, "--html", page])
            self.assertEqual(page.read_bytes(), (HERE / "index.html").read_bytes())


if __name__ == "__main__":
    unittest.main()

"""Exercise the public Gerber CLI, including its exit status."""
import json
import subprocess
import sys
import tempfile
import unittest
import zipfile
from pathlib import Path

CLI = Path(__file__).resolve().parents[1] / "tools" / "gerber_gate.py"

class TestGerberCLI(unittest.TestCase):
    def run_gate(self, rows):
        with tempfile.TemporaryDirectory() as temp:
            root = Path(temp)
            board, gerber, report = (root / name for name in ("board.json", "gerber.zip", "report.json"))
            board.write_text(json.dumps({
                "board_outline_mm": {"width_mm": 10, "height_mm": 10},
                "summary": {"via_count": 0, "component_count": 2},
                "components": [{"designator": "R1"}, {"designator": "C1"}],
            }), encoding="utf-8")
            with zipfile.ZipFile(gerber, "w") as archive:
                archive.writestr("Gerber_BoardOutlineLayer.GKO", "%FSLAX45Y45*%\n%MOMM*%\nX0Y0D02*\nX1000000Y1000000D01*\n")
                archive.writestr("Gerber_TopLayer.GTL", "G04 test*\n")
                if rows is not None:
                    archive.writestr("FlyingProbeTesting.json", json.dumps({
                        "components": {"fields": ["COMPONENT_NAME"], "rows": rows},
                    }))
            result = subprocess.run(
                [sys.executable, str(CLI), "--board", str(board), "--gerber", str(gerber), "--output", str(report)],
                capture_output=True, encoding="utf-8", timeout=10,
            )
            return result, json.loads(report.read_text(encoding="utf-8"))

    def test_match_exits_zero(self):
        proc, report = self.run_gate([["R1"], ["C1"]])
        self.assertEqual(proc.returncode, 0, proc.stderr)
        self.assertTrue(proc.stdout.startswith("[OK]"))
        self.assertTrue(report["passed"])
        self.assertTrue(report["checks"]["components"]["identity_verified"])

    def test_duplicate_exits_nonzero_and_keeps_report(self):
        proc, report = self.run_gate([["R1"], ["C1"], ["R1"]])
        self.assertEqual(proc.returncode, 1)
        self.assertTrue(proc.stdout.startswith("[FAIL]"))
        self.assertFalse(report["passed"])
        self.assertFalse(report["checks"]["components"]["identity_verified"])

    def test_optional_flying_probe_is_not_required(self):
        proc, report = self.run_gate(None)
        self.assertEqual(proc.returncode, 0, proc.stderr)
        self.assertTrue(report["passed"])
        self.assertFalse(report["checks"]["components"]["identity_verified"])

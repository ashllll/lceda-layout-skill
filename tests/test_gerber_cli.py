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

    def test_strict_dfm_catches_tht_paste_ep_solid_paste_and_via_in_gts(self):
        with tempfile.TemporaryDirectory() as temp:
            root = Path(temp)
            board, gerber, report = (root / name for name in ("board.json", "gerber.zip", "report.json"))
            board.write_text(json.dumps({
                "board_outline_mm": {"width_mm": 20.0, "height_mm": 20.0},
                "summary": {"via_count": 1, "component_count": 2},
                "components": [{"designator": "PG1"}, {"designator": "U1"}],
                "pads": [
                    {"designator": "PG1", "pad_num": "1", "pad_type": "THT", "layer_id": 12, "x_mm": 5.0, "y_mm": 5.0, "width_mm": 1.6, "height_mm": 1.6, "hole_mm": 1.0, "angle_deg": 0.0},
                    {"designator": "U1", "pad_num": "EP", "pad_type": "SMD", "layer_id": 1, "x_mm": 12.0, "y_mm": 12.0, "width_mm": 2.0, "height_mm": 2.0, "hole_mm": 0.0, "angle_deg": 0.0},
                ],
                "vias": [{"id": "v1", "net": "GND", "x_mm": 15.0, "y_mm": 12.0, "hole_mm": 0.3, "diameter_mm": 0.6}],
            }), encoding="utf-8")
            with zipfile.ZipFile(gerber, "w") as archive:
                archive.writestr("Gerber_BoardOutlineLayer.GKO", "%FSLAX45Y45*%\n%MOMM*%\nX0Y0D02*\nX2000000Y2000000D01*\n")
                archive.writestr("Gerber_TopLayer.GTL", "G04 test*\n")
                archive.writestr("Drill_PTH_Through_Via.DRL", "M48\nMETRIC,LZ,0000.00000\nT01C0.30000\n%\nT01\nX15.0Y12.0\n")
                archive.writestr("Drill_PTH_Through.DRL", "M48\nMETRIC,LZ,0000.00000\nT01C0.30000\nT02C1.00000\n%\nT01\nX15.0Y12.0\nT02\nX5.0Y5.0\n")
                # Bad GTP: flashes paste over THT pogo pin at (5,5) AND 100% 2.0x2.0 paste over U1 EP at (12,12)
                archive.writestr(
                    "Gerber_TopPasteMaskLayer.GTP",
                    "%FSLAX45Y45*%\n%MOMM*%\n%ADD10C,1.2*%\n%ADD11R,2.0X2.0*%\nD10*\nX500000Y500000D03*\nD11*\nX1200000Y1200000D03*\nM02*\n",
                )
                # Bad GTS: opening overlaps via drill at (15,12)
                archive.writestr(
                    "Gerber_TopSolderMaskLayer.GTS",
                    "%FSLAX45Y45*%\n%MOMM*%\n%ADD10R,1.0X1.0*%\nD10*\nX1460000Y1200000D03*\nM02*\n",
                )
            proc = subprocess.run(
                [sys.executable, str(CLI), "--board", str(board), "--gerber", str(gerber), "--output", str(report), "--strict-dfm"],
                capture_output=True, encoding="utf-8", timeout=15,
            )
            rep = json.loads(report.read_text(encoding="utf-8"))
            self.assertEqual(proc.returncode, 1)
            self.assertFalse(rep["passed"])
            dfm = rep["checks"]["cam_dfm"]
            self.assertFalse(dfm["passed"])
            self.assertEqual(dfm["tht_paste_hit_count"], 1)
            self.assertEqual(dfm["ep_solid_paste_warning_count"], 1)
            self.assertEqual(dfm["via_drill_in_solder_mask_count"], 1)

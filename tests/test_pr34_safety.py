"""Regression tests for PR #34 review hardening."""
import hashlib
import json
import sys
import tempfile
import unittest
import zipfile
from pathlib import Path
from unittest.mock import patch

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "tools"))
import auto_cleaner
import cli_bridge
import epru_reader
import gerber_gate
import route_score
import visual_report

BOARD = ROOT / "cases/case4_foc_board2/input/FOC_LL_Board2.zip"
RULES = ROOT / "rules/lceda-rules.yaml"

class TestPr34Safety(unittest.TestCase):
    def test_via_process_exception_requires_explicit_matching_net(self):
        p = {"pad_type": "SMD", "net": "GND", "x_mm": 0, "y_mm": 0, "width_mm": 1, "height_mm": 1}
        v = {"id": "v1", "net": "GND", "x_mm": 0, "y_mm": 0, "hole_mm": .3}
        board = {"pads": [p], "vias": [v]}
        rules = route_score.load_rules_yaml(RULES)
        self.assertEqual(route_score.evaluate_board(board, rules)["metrics"]["via_in_pad_count"], 1)
        board["fabrication"] = {"resin_plugged_via_ids": ["v1"]}
        m = route_score.evaluate_board(board, rules)["metrics"]
        self.assertEqual(m["via_in_pad_count"], 0)
        self.assertEqual(m["via_in_pad_declared_count"], 1)
        p["net"] = "OTHER"
        self.assertEqual(route_score.evaluate_board(board, rules)["metrics"]["via_in_pad_count"], 1)

    def test_complex_pour_not_silently_passed(self):
        self.assertTrue(epru_reader._simple_polygon_path([[0,0,"L",100,0,100,100,0,100]]))
        self.assertFalse(epru_reader._simple_polygon_path([[0,0,1,0,1,1],[.2,.2,.8,.2,.8,.8]]))
        self.assertFalse(epru_reader._simple_polygon_path([0,0,"ARC",90,1,1]))
        a = route_score.evaluate_board({"pours": [{"net":"SW", "area_mm2":90, "geometry_exact":False}]}, route_score.load_rules_yaml(RULES))
        self.assertEqual(a["metrics"]["sw_pour_unverified_count"], 1)
        self.assertEqual(a["metrics"]["sw_pour_oversize_count"], 0)

    def test_reject_ambiguous_archive(self):
        with tempfile.TemporaryDirectory() as d:
            p = Path(d) / "two.zip"
            with zipfile.ZipFile(p, "w") as z:
                z.writestr("a.epcb2","")
                z.writestr("b.epru","")
            with self.assertRaisesRegex(ValueError, "多个 PCB"):
                epru_reader.parse_epru(p)

    def test_review_default_does_not_write_and_experimental_rejects_overwrite(self):
        with tempfile.TemporaryDirectory() as d:
            out = Path(d) / "candidate.zip"
            r = auto_cleaner.clean_epro2_clone(BOARD, out, RULES)
            self.assertEqual(r["mode"], "review_only")
            self.assertFalse(out.exists())
            out.write_bytes(b"precious existing file")
            with self.assertRaises(FileExistsError):
                auto_cleaner.clean_epro2_clone(BOARD, out, RULES, experimental_apply=True)
            self.assertEqual(out.read_bytes(), b"precious existing file")

    def test_experimental_copy_preserves_original(self):
        original_hash = hashlib.sha256(BOARD.read_bytes()).hexdigest()
        with tempfile.TemporaryDirectory() as d:
            out = Path(d) / "candidate.zip"
            r = auto_cleaner.clean_epro2_clone(BOARD, out, RULES, experimental_apply=True)
            self.assertEqual(r["mode"], "experimental_copy")
            self.assertTrue(r["requires_official_drc"])
            self.assertTrue(out.is_file())
            self.assertEqual(hashlib.sha256(BOARD.read_bytes()).hexdigest(), original_hash)
            self.assertEqual(epru_reader.parse_epru(out)["summary"]["component_count"], 133)

    def test_locked_trace_preserved(self):
        recs = [{"id": "locked", "body": {"netName":"SIG", "layerId":1, "width":10, "startX":0, "startY":0, "endX":1, "endY":0, "locked":True}}]
        deleted, changed, _ = auto_cleaner._clean_pcb_line_records(recs, {})
        self.assertNotIn("locked", deleted)
        self.assertNotIn("locked", changed)

    def test_score_models_cannot_be_mixed(self):
        with self.assertRaisesRegex(ValueError, "版本不一致"):
            route_score.compare_audits({"cost_score":{"total":0}}, {"score_model":"extended-dfm-v1","cost_score":{"total":1}})

    def test_empty_report_not_a_pass(self):
        html = visual_report.render_html_report({}, {})
        self.assertIn("不代表全部规则通过", html)
        self.assertIn("仅显示审计样本", html)
        self.assertNotIn("当前板卡通过全部机检判据", html)

    def test_report_never_overwrites_source(self):
        with self.assertRaises(ValueError):
            visual_report.generate_report_from_project(BOARD, RULES, BOARD)

    def test_cli_path_preferred(self):
        with patch("cli_bridge.shutil.which", return_value="/test/lceda-pro"):
            self.assertEqual(cli_bridge.detect_default_cli(), "/test/lceda-pro")

    def test_real_board2_gerber_identity_and_counts(self):
        b = epru_reader.parse_epru(BOARD)
        self.assertEqual((b["summary"]["component_count"],b["summary"]["pad_count"],b["summary"]["via_count"]), (133,491,432))
        with tempfile.TemporaryDirectory() as d:
            p = Path(d)/"board.json"
            p.write_text(json.dumps(b), encoding="utf-8")
            result = gerber_gate.verify_gerber_consistency(p, BOARD.parent/"gerber.zip")
            self.assertTrue(result["passed"])
            self.assertTrue(result["checks"]["components"]["identity_verified"])

    def test_gerber_duplicate_component_rows_fail(self):
        b = epru_reader.parse_epru(BOARD)
        with tempfile.TemporaryDirectory() as d:
            p = Path(d)/"board.json"
            p.write_text(json.dumps(b), encoding="utf-8")
            g = Path(d)/"modified.zip"
            with zipfile.ZipFile(BOARD.parent/"gerber.zip") as src, zipfile.ZipFile(g, "w") as dst:
                for name in src.namelist():
                    data = src.read(name)
                    if name.lower() == "flyingprobetesting.json":
                        obj = json.loads(data)
                        obj["components"]["rows"].append(obj["components"]["rows"][0])
                        data = json.dumps(obj).encode()
                    dst.writestr(name, data)
            self.assertFalse(gerber_gate.verify_gerber_consistency(p, g)["checks"]["components"]["passed"])

    def test_drc_cli_must_exit_nonzero_when_native_call_fails(self):
        failure = {"ok":False,"result":{"json":{"ok":False,"error":{"code":"REQUEST_TIMEOUT"}}}}
        with patch("cli_bridge.run_drc_and_repour", return_value=failure), patch("sys.argv", ["cli_bridge.py","--drc","board.eprj3"]):
            with self.assertRaises(SystemExit) as e:
                cli_bridge.main()
            self.assertNotEqual(e.exception.code,0)

    def test_drc_cli_must_exit_nonzero_when_drc_fails(self):
        failure = {"ok":True,"result":{"json":{"ok":True,"value":{"passed":False,"repourErr":None}}}}
        with patch("cli_bridge.run_drc_and_repour", return_value=failure), patch("sys.argv", ["cli_bridge.py","--drc","board.eprj3"]):
            with self.assertRaises(SystemExit) as e:
                cli_bridge.main()
            self.assertNotEqual(e.exception.code,0)

    def test_drc_cli_pass_requires_repour_success(self):
        failure = {"ok":True,"result":{"json":{"ok":True,"value":{"passed":True,"repourErr":"failed"}}}}
        with patch("cli_bridge.run_drc_and_repour", return_value=failure), patch("sys.argv", ["cli_bridge.py","--drc","board.eprj3"]):
            with self.assertRaises(SystemExit) as e:
                cli_bridge.main()
            self.assertNotEqual(e.exception.code,0)

    def test_drc_cli_success_with_repour_and_strict_pass(self):
        success = {"ok":True,"result":{"json":{"ok":True,"value":{"passed":True,"repourOk":29,"repourErr":None}}}}
        with patch("cli_bridge.run_drc_and_repour", return_value=success), patch("sys.argv", ["cli_bridge.py","--drc","board.eprj3"]):
            cli_bridge.main()
        self.assertTrue(success["verified"])

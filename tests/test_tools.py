"""自动化单元测试：覆盖 epru_reader、route_score、drc_triage、cli_bridge、extract_layout 与 gerber_gate。"""

import json
import sys
import tempfile
import unittest
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "tools"))

import cli_bridge
import drc_triage
import epru_reader
import extract_layout
import route_score


class TestEpruUnitConversion(unittest.TestCase):
    def test_rule_unit_trap_conversion(self):
        # RULE 字段写着 unit="mm"，但实际数值为 mil（11.811 mil = 0.300 mm）
        sample = {"unit": "mm", "holeClearance": 11.811, "minRadius": 9.8425, "layerId": 1}
        converted = epru_reader._convert_rule_values_from_mil(sample)
        self.assertAlmostEqual(converted["holeClearance"], 0.3, places=3)
        self.assertAlmostEqual(converted["minRadius"], 0.25, places=3)
        self.assertEqual(converted["layerId"], 1)

    def test_case1_expected_board_json_integrity(self):
        board_path = ROOT / "cases/case1_dual_foc_6layer/expected/board.json"
        board = json.loads(board_path.read_text(encoding="utf-8"))
        self.assertEqual(board["parse_stats"]["parse_errors"], 0)
        self.assertEqual(board["summary"]["component_count"], 133)
        self.assertEqual(board["summary"]["line_count"], 1834)
        self.assertEqual(board["summary"]["via_count"], 364)
        self.assertAlmostEqual(board["board_outline_mm"]["width_mm"], 62.0, places=2)
        self.assertAlmostEqual(board["board_outline_mm"]["height_mm"], 42.0, places=2)

    def test_epcb2_wal_tombstone_folding_and_non_copper_separation(self):
        raw_lines = [
            '{"type":"DOCHEAD","ticket":1}||{"docType":"PCB","uuid":"pcb1"}|',
            '{"type":"LAYER","ticket":1,"id":"[\\"LAYER\\",1]"}||{"layerId":1,"layerName":"TopLayer","layerType":"TOP","use":true}|',
            '{"type":"LAYER","ticket":1,"id":"[\\"LAYER\\",3]"}||{"layerId":3,"layerName":"TopSilkLayer","layerType":"SILK","use":true}|',
            '{"type":"COMPONENT","ticket":10,"id":"c_old"}||{"x":100,"y":100,"layerId":1,"attrs":{"Designator":"U_OLD"}}|',
            '{"type":"COMPONENT","ticket":20,"id":"c_old"}||null|',
            '{"type":"COMPONENT","ticket":21,"id":"c_live"}||{"x":200,"y":200,"layerId":1,"attrs":{"Designator":"U1"}}|',
            '{"type":"VIA","ticket":10,"id":"v1"}||{"centerX":100,"centerY":100,"holeDiameter":11.811,"viaDiameter":23.622,"netName":"GND"}|',
            '{"type":"VIA","ticket":30,"id":"v1"}||{"centerX":300,"centerY":400,"holeDiameter":11.811,"viaDiameter":23.622,"netName":"GND"}|',
            '{"type":"LINE","ticket":15,"id":"ln_cu"}||{"layerId":1,"netName":"3V3","startX":0,"startY":0,"endX":100,"endY":0,"width":10}|',
            '{"type":"LINE","ticket":16,"id":"ln_silk"}||{"layerId":3,"netName":"","startX":0,"startY":0,"endX":50,"endY":50,"width":6}|',
            '{"type":"POLY","ticket":10,"id":"out1"}||{"layerId":11,"path":["R",0,1000,1000,1000,0,0]}|',
            '{"type":"POLY","ticket":25,"id":"out1"}||{"layerId":11,"path":["R",0,2000,2000,2000,0,0]}|',
        ]
        with tempfile.TemporaryDirectory() as td:
            ep = Path(td) / "wal_test.epcb2"
            ep.write_text("\n".join(raw_lines) + "\n", encoding="utf-8")
            board = epru_reader.parse_epru(ep)
        self.assertEqual(board["summary"]["component_count"], 1)
        self.assertEqual(board["components"][0]["designator"], "U1")
        self.assertEqual(board["summary"]["via_count"], 1)
        self.assertAlmostEqual(board["vias"][0]["x_mm"], 300 * 0.0254, places=3)
        self.assertEqual(board["summary"]["line_count"], 1)
        self.assertEqual(board["summary"]["graphic_line_count"], 1)
        self.assertAlmostEqual(board["board_outline_mm"]["width_mm"], 2000 * 0.0254, places=2)


class TestRouteScore(unittest.TestCase):
    def test_load_rules_and_evaluate_case1(self):
        board = json.loads((ROOT / "cases/case1_dual_foc_6layer/expected/board.json").read_text(encoding="utf-8"))
        rules = route_score.load_rules_yaml(ROOT / "rules/lceda-rules.yaml")
        audit = route_score.evaluate_board(board, rules)
        m = audit["metrics"]
        self.assertEqual(m["total_lines"], 1834)
        self.assertEqual(m["non_45_segment_count"], 0)
        self.assertEqual(m["fragment_lt_0_5mm_count"], 725)
        self.assertEqual(m["long_diagonal_gt_3mm_count"], 1)
        self.assertEqual(m["component_passthrough_count"], 8)
        self.assertGreater(audit["cost_score"]["total"], 0)

    def test_long_diagonal_and_component_passthrough_detection(self):
        rules = route_score.load_rules_yaml(ROOT / "rules/lceda-rules.yaml")
        synthetic_board = {
            "source_file": "synthetic.epro2",
            "layers": [{"layer_id": 1, "layer_name": "TopLayer"}],
            "components": [
                {"id": "c1", "name": "100nF", "layer_id": 1, "x_mm": 10.0, "y_mm": 10.0, "angle_deg": 0.0},
            ],
            "lines": [
                # 横穿 100nF 电容中心 (10,10) 的水平线
                {"id": "l1", "net": "SIG_A", "layer_id": 1, "start_mm": [8.0, 10.0], "end_mm": [12.0, 10.0], "length_mm": 4.0, "angle_deg": 0.0},
                # 5.66mm 长 45° 斜拉线（违反 RT-11B >3.0mm）
                {"id": "l2", "net": "SIG_B", "layer_id": 1, "start_mm": [20.0, 20.0], "end_mm": [24.0, 24.0], "length_mm": 5.657, "angle_deg": 45.0},
                # 1.0mm 短 45° 转角过渡（合法）
                {"id": "l3", "net": "SIG_C", "layer_id": 1, "start_mm": [30.0, 30.0], "end_mm": [30.707, 30.707], "length_mm": 1.0, "angle_deg": 45.0},
            ],
            "vias": [],
        }
        audit = route_score.evaluate_board(synthetic_board, rules)
        m = audit["metrics"]
        self.assertEqual(m["long_diagonal_gt_3mm_count"], 1)
        self.assertEqual(m["component_passthrough_count"], 1)
        self.assertEqual(audit["violations_sample"]["long_diagonal_segments"][0]["net"], "SIG_B")
        self.assertEqual(audit["violations_sample"]["component_passthroughs"][0]["component"], "100nF")

    def test_compare_audits_detects_regression(self):
        before = {"cost_score": {"total": 1000.0}}
        better = {"cost_score": {"total": 800.0}}
        worse = {"cost_score": {"total": 1200.0}}
        self.assertTrue(route_score.compare_audits(before, better)["improved"])
        self.assertTrue(route_score.compare_audits(before, worse)["rollback_required"])

    def test_via_in_solder_mask_and_l4_double_mirror_detection(self):
        rules = route_score.load_rules_yaml(ROOT / "rules/lceda-rules.yaml")
        synthetic_board = {
            "source_file": "dfm_mask_silk.epcb2",
            "layers": [
                {"layer_id": 1, "layer_name": "TopLayer", "layer_type": "TOP"},
                {"layer_id": 3, "layer_name": "TopSilkLayer", "layer_type": "SILK"},
                {"layer_id": 4, "layer_name": "BottomSilkLayer", "layer_type": "SILK"},
            ],
            "components": [],
            "pads": [
                {
                    "component_id": "c1",
                    "designator": "C1",
                    "pad_num": "1",
                    "net": "GND",
                    "layer_id": 1,
                    "pad_type": "SMD",
                    "x_mm": 10.0,
                    "y_mm": 10.0,
                    "width_mm": 1.0,
                    "height_mm": 1.0,
                    "hole_mm": 0.0,
                    "angle_deg": 0.0,
                    "top_solder_exp_mm": 0.05,
                }
            ],
            # Via center at x=10.67: dist to pad copper edge (10.5) is 0.17mm > hole_r+0.01 (0.16mm),
            # so not Via-in-Pad, but dist to GTS edge (10.55) is 0.12mm < hole_r (0.15mm) -> Via-in-GTS!
            "vias": [
                {"id": "v_gts", "net": "GND", "x_mm": 10.67, "y_mm": 10.0, "hole_mm": 0.3, "diameter_mm": 0.6}
            ],
            "lines": [
                # Non-copper silk line passed in lines[] must be filtered out
                {"id": "l_silk", "net": "", "layer_id": 3, "start_mm": [0.0, 0.0], "end_mm": [1.0, 2.0], "length_mm": 2.236, "angle_deg": 63.43}
            ],
            "strings": [
                {"id": "s_l4_bad", "text": "GND", "layer_id": 4, "x_mm": 5.0, "y_mm": 5.0, "height_mm": 1.0, "stroke_width_mm": 0.15, "mirror": True},
                {"id": "s_l4_ok", "text": "3V3", "layer_id": 4, "x_mm": 8.0, "y_mm": 5.0, "height_mm": 1.0, "stroke_width_mm": 0.15, "mirror": False},
            ],
        }
        audit = route_score.evaluate_board(synthetic_board, rules)
        m = audit["metrics"]
        self.assertEqual(m["total_lines"], 0)
        self.assertEqual(m["via_in_pad_count"], 0)
        self.assertEqual(m["via_in_solder_mask_count"], 1)
        self.assertEqual(m["silkscreen_issue_count"], 1)
        self.assertEqual(audit["violations_sample"]["silkscreen_issues"][0]["issue_type"], "l4_double_mirror")


class TestDrcTriageAndCircuitBreaker(unittest.TestCase):
    def test_circuit_breaker_triggers(self):
        self.assertFalse(drc_triage.should_trip_circuit_breaker([10]))
        self.assertFalse(drc_triage.should_trip_circuit_breaker([10, 6]))
        self.assertTrue(drc_triage.should_trip_circuit_breaker([10, 12]))      # 反弹立即熔断
        self.assertTrue(drc_triage.should_trip_circuit_breaker([4, 4, 4]))     # 连续2次未降熔断
        self.assertFalse(drc_triage.should_trip_circuit_breaker([4, 2, 0]))    # 正常清零

    def test_case3_clustering_and_rollback(self):
        sample_path = ROOT / "cases/case3_conflict_recovery/input/sample_drc_violations.json"
        raw = json.loads(sample_path.read_text(encoding="utf-8"))["violations"]
        triage = drc_triage.cluster_drc_violations(raw)
        self.assertEqual(triage["raw_count"], 5)
        self.assertEqual(triage["deduped_count"], 4)
        self.assertEqual(len(triage["congested_zones"]), 1)

        with tempfile.TemporaryDirectory() as td:
            dummy = Path(td) / "demo.eprj3"
            dummy.write_text("original", encoding="utf-8")
            tx = drc_triage.apply_transactional_fix(
                dummy,
                [4, 4, 4],
                fix_callback=lambda _: dummy.write_text("mutated", encoding="utf-8"),
            )
            self.assertTrue(tx["circuit_breaker_tripped"])
            self.assertTrue(tx["rolled_back"])
            self.assertEqual(dummy.read_text(encoding="utf-8"), "original")


class TestCliBridgeAndDatasheet(unittest.TestCase):
    def test_open_project_rejects_epro2(self):
        with self.assertRaises(ValueError):
            cli_bridge.open_project(Path("lceda-pro.exe"), Path("FOC_LL.epro2"))

    def test_open_project_rejects_missing_eprj3(self):
        with self.assertRaises(FileNotFoundError):
            cli_bridge.open_project(Path("lceda-pro.exe"), Path("nonexistent_demo.eprj3"))

    def test_extract_first_pcb_uuid_and_js_builder(self):
        with tempfile.TemporaryDirectory() as td:
            eprj = Path(td) / "demo.eprj3"
            eprj.write_text(
                json.dumps({"profile": {"pcbs": {"5e54e03f8ccaa776": {"uuid": "5e54e03f8ccaa776", "title": "PCB1"}}}}),
                encoding="utf-8",
            )
            pcb_uuid = cli_bridge.extract_first_pcb_uuid(eprj)
            self.assertEqual(pcb_uuid, "5e54e03f8ccaa776")
            js = cli_bridge.build_repour_and_drc_js(fallback_pcb_uuid=pcb_uuid, wait_ms=3000)
            self.assertIn("eda.dmt_Project.getCurrentProjectInfo()", js)
            self.assertIn("eda.dmt_EditorControl.openDocument(pcbUuid)", js)
            self.assertIn('"5e54e03f8ccaa776"', js)
            self.assertIn("3000", js)

    def test_datasheet_missing_layout_marks_blocked(self):
        res = extract_layout.map_to_measurable_criteria([], doc_name="empty.pdf")
        self.assertEqual(res["status"], "blocked")

    def test_datasheet_chinese_layout_guidelines_extraction(self):
        pages = [
            "7.4.1 布局指南\n"
            "• 输入电容器和输出电容器应放置在尽可能靠近器件的位置。\n"
            "• SW 布线应尽可能短且宽，从而最大限度地减小辐射发射。\n"
            "• 不允许开关电流在器件下流过。\n"
        ]
        entries = extract_layout.extract_layout_from_pages(pages)
        types = {e["type"] for e in entries}
        self.assertEqual(len(entries), 3)
        self.assertEqual(types, {"位置", "形状", "层"})

    def test_datasheet_english_layout_guide_multiline_callout(self):
        pages = [
            "LAYOUT GUIDE\n"
            "Keep the path short\n"
            "and wide for low\n"
            "resistance\n"
            "Cin as close as\n"
            "possible to VIN\n"
        ]
        entries = extract_layout.extract_layout_from_pages(pages)
        self.assertGreaterEqual(len(entries), 2)
        self.assertTrue(any(e["type"] == "位置" for e in entries))
        self.assertTrue(any(e["type"] == "形状" for e in entries))


class TestGerberGateReport(unittest.TestCase):
    def test_case1_gerber_gate_passed(self):
        report_path = ROOT / "cases/case1_dual_foc_6layer/expected/gerber_gate_report.json"
        report = json.loads(report_path.read_text(encoding="utf-8"))
        self.assertTrue(report["passed"])
        self.assertEqual(report["checks"]["via_drills"]["gerber_via_drl_hits"], 364)


if __name__ == "__main__":
    unittest.main()

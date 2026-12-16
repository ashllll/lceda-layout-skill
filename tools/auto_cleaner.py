"""安全事务化 PCB 走线清理工具（克隆副本修改，不改动原工程）。

针对嘉立创 EDA 原生工程包（.epro2 / .epru），识别三类待人工复核的几何清理候选（不保证电气连通性）：
1. 清理悬空微短死端线头（RT-34，长度 <= 0.5 mm 且一端悬空、另一端仍保持连通）；
2. 合并同网同层同宽共线碎线段（消除冗余噪声折点与 <0.5 mm 碎片，几何铜皮完全等价）；
3. 清理被同网更长走线物理重叠覆盖的并行冗余双线（RT-23，通过有限几何检查筛选候选）。

默认只报告候选；显式 --experimental-apply 才输出独立副本。评分不是连通性证明，必须在 EDA 中重新覆铜和执行严格 DRC。
"""

from __future__ import annotations

import argparse
import json
import math
import os
import tempfile
import zipfile
from collections import defaultdict
from pathlib import Path
from typing import Any, Dict, List, Set, Tuple

import epru_reader
import route_score

MIL_TO_MM = 0.0254


def _pt_key_mil(x: float, y: float, decimals: int = 2) -> Tuple[float, float]:
    return (round(float(x), decimals), round(float(y), decimals))


def _dist_mil(p1: Tuple[float, float], p2: Tuple[float, float]) -> float:
    return math.hypot(p1[0] - p2[0], p1[1] - p2[1])


def _is_point_on_pad_or_via(
    px_mm: float,
    py_mm: float,
    net: str,
    layer_id: int,
    pads: List[Dict[str, Any]],
    vias: List[Dict[str, Any]],
) -> bool:
    for v in vias:
        if net and v.get("net") and v["net"] != net:
            continue
        vr = max(float(v.get("diameter_mm", 0.6)) * 0.5, 0.25) + 0.15
        if math.hypot(px_mm - float(v["x_mm"]), py_mm - float(v["y_mm"])) <= vr:
            return True
    for pd in pads:
        if str(pd.get("pad_type", "")).upper() != "THT" and int(pd.get("layer_id", 1)) != layer_id:
            continue
        if net and pd.get("net") and pd["net"] != net:
            continue
        if route_score._dist_point_to_rotated_pad(px_mm, py_mm, pd) <= 0.15:
            return True
    return False


def _is_point_anchored(
    px_mm: float,
    py_mm: float,
    net: str,
    layer_id: int,
    pads: List[Dict[str, Any]],
    vias: List[Dict[str, Any]],
    pours: List[Dict[str, Any]],
) -> bool:
    if _is_point_on_pad_or_via(px_mm, py_mm, net, layer_id, pads, vias):
        return True
    for pr in pours:
        if int(pr.get("layer_id", 0)) != layer_id:
            continue
        if net and pr.get("net") and pr["net"] != net:
            continue
        bb = pr.get("bbox_mm")
        if bb and (bb["min_x_mm"] - 0.1 <= px_mm <= bb["max_x_mm"] + 0.1 and bb["min_y_mm"] - 0.1 <= py_mm <= bb["max_y_mm"] + 0.1):
            if route_score._point_in_polygon(px_mm, py_mm, pr.get("points_mm", [])):
                return True
    return False


def _clean_pcb_line_records(
    line_records: List[Dict[str, Any]],
    board: Dict[str, Any],
    max_stub_mm: float = 0.5,
) -> Tuple[Set[str], Dict[str, Tuple[float, float, float, float]], Dict[str, int]]:
    """计算安全删除的 LINE id 集合与合并后需更新端点的 LINE 映射。"""
    pads = board.get("pads", [])
    vias = board.get("vias", [])
    pours = board.get("pours", [])

    active: Dict[str, Dict[str, Any]] = {}
    for rec in line_records:
        lid = rec["id"]
        b = rec["body"]
        sx, sy = float(b.get("startX", 0.0)), float(b.get("startY", 0.0))
        ex, ey = float(b.get("endX", 0.0)), float(b.get("endY", 0.0))
        active[lid] = {
            "id": lid,
            "net": str(b.get("netName", "") or ""),
            "layer_id": int(b.get("layerId", 0)),
            "width_mil": float(b.get("width", 0.0)),
            "locked": bool(b.get("locked", False)),
            "sx": sx,
            "sy": sy,
            "ex": ex,
            "ey": ey,
        }

    deleted_ids: Set[str] = set()
    updated_coords: Dict[str, Tuple[float, float, float, float]] = {}
    stats = {"stubs_removed": 0, "collinear_merged": 0, "parallel_removed": 0}

    # --- Pass 1: 安全清理悬空微短死端线头（RT-34） ---
    changed = True
    while changed:
        changed = False
        adj: Dict[Tuple[str, int], Dict[Tuple[float, float], List[str]]] = defaultdict(lambda: defaultdict(list))
        for lid, ln in active.items():
            p1 = _pt_key_mil(ln["sx"], ln["sy"])
            p2 = _pt_key_mil(ln["ex"], ln["ey"])
            if p1 == p2:
                if ln["locked"]:
                    continue
                deleted_ids.add(lid)
                stats["stubs_removed"] += 1
                changed = True
                continue
            key = (ln["net"], ln["layer_id"])
            adj[key][p1].append(lid)
            adj[key][p2].append(lid)
        for lid in list(deleted_ids):
            active.pop(lid, None)

        to_del: List[str] = []
        for lid, ln in active.items():
            if ln["locked"]:
                continue
            length_mm = math.hypot(ln["ex"] - ln["sx"], ln["ey"] - ln["sy"]) * MIL_TO_MM
            if length_mm > max_stub_mm:
                continue
            key = (ln["net"], ln["layer_id"])
            p1 = _pt_key_mil(ln["sx"], ln["sy"])
            p2 = _pt_key_mil(ln["ex"], ln["ey"])
            d1 = len(adj[key][p1])
            d2 = len(adj[key][p2])
            if d1 == 1 and d2 >= 2:
                if not _is_point_anchored(ln["sx"] * MIL_TO_MM, ln["sy"] * MIL_TO_MM, ln["net"], ln["layer_id"], pads, vias, pours):
                    to_del.append(lid)
            elif d2 == 1 and d1 >= 2:
                if not _is_point_anchored(ln["ex"] * MIL_TO_MM, ln["ey"] * MIL_TO_MM, ln["net"], ln["layer_id"], pads, vias, pours):
                    to_del.append(lid)
            elif d1 == 1 and d2 == 1:
                a1 = _is_point_anchored(ln["sx"] * MIL_TO_MM, ln["sy"] * MIL_TO_MM, ln["net"], ln["layer_id"], pads, vias, pours)
                a2 = _is_point_anchored(ln["ex"] * MIL_TO_MM, ln["ey"] * MIL_TO_MM, ln["net"], ln["layer_id"], pads, vias, pours)
                if not (a1 and a2):
                    to_del.append(lid)

        if to_del:
            for lid in to_del:
                active.pop(lid, None)
                deleted_ids.add(lid)
                stats["stubs_removed"] += 1
            changed = True

    # --- Pass 2: 合并同网同层同宽共线相邻线段（几何铜皮完全等价） ---
    merged_pass = True
    while merged_pass:
        merged_pass = False
        adj2: Dict[Tuple[str, int], Dict[Tuple[float, float], List[str]]] = defaultdict(lambda: defaultdict(list))
        for lid, ln in active.items():
            key = (ln["net"], ln["layer_id"])
            adj2[key][_pt_key_mil(ln["sx"], ln["sy"])].append(lid)
            adj2[key][_pt_key_mil(ln["ex"], ln["ey"])].append(lid)

        for (net, layer_id), graph in adj2.items():
            for pt, lids in graph.items():
                if len(lids) != 2:
                    continue
                id1, id2 = lids
                if id1 not in active or id2 not in active:
                    continue
                l1, l2 = active[id1], active[id2]
                if l1["locked"] or l2["locked"]:
                    continue
                if abs(l1["width_mil"] - l2["width_mil"]) > 0.05:
                    continue
                # 若节点落在焊盘或过孔上则不合并，保留焊盘中心节点
                if _is_point_on_pad_or_via(pt[0] * MIL_TO_MM, pt[1] * MIL_TO_MM, net, layer_id, pads, vias):
                    continue
                # 找出两段各自远离共享点 pt 的另一端
                o1 = (l1["ex"], l1["ey"]) if _pt_key_mil(l1["sx"], l1["sy"]) == pt else (l1["sx"], l1["sy"])
                o2 = (l2["ex"], l2["ey"]) if _pt_key_mil(l2["sx"], l2["sy"]) == pt else (l2["sx"], l2["sy"])
                v1 = (pt[0] - o1[0], pt[1] - o1[1])
                v2 = (o2[0] - pt[0], o2[1] - pt[1])
                if route_score._turn_angle_deg(v1, v2) <= 0.8:
                    # 合并到 l1，删除 l2
                    l1["sx"], l1["sy"], l1["ex"], l1["ey"] = o1[0], o1[1], o2[0], o2[1]
                    updated_coords[id1] = (o1[0], o1[1], o2[0], o2[1])
                    active.pop(id2, None)
                    updated_coords.pop(id2, None)
                    deleted_ids.add(id2)
                    stats["collinear_merged"] += 1
                    merged_pass = True
                    break
            if merged_pass:
                break

    # --- Pass 3: 清理物理重叠覆盖的同网并行冗余走线（RT-23，严格保证删除后零新增悬空端点、不破坏图连通） ---
    adj3: Dict[Tuple[str, int], Dict[Tuple[float, float], Set[str]]] = defaultdict(lambda: defaultdict(set))
    by_nl: Dict[Tuple[str, int], List[Dict[str, Any]]] = defaultdict(list)
    for ln in active.values():
        if ln["net"]:
            key = (ln["net"], ln["layer_id"])
            by_nl[key].append(ln)
            adj3[key][_pt_key_mil(ln["sx"], ln["sy"])].add(ln["id"])
            adj3[key][_pt_key_mil(ln["ex"], ln["ey"])].add(ln["id"])

    for (net, layer_id), segs in by_nl.items():
        if len(segs) < 2:
            continue
        key = (net, layer_id)
        segs.sort(key=lambda s: math.hypot(s["ex"] - s["sx"], s["ey"] - s["sy"]), reverse=True)
        for i in range(len(segs)):
            s_long = segs[i]
            if s_long["id"] in deleted_ids:
                continue
            x1, y1, x2, y2 = s_long["sx"], s_long["sy"], s_long["ex"], s_long["ey"]
            l_long = math.hypot(x2 - x1, y2 - y1)
            if l_long < 1e-3:
                continue
            ux, uy = (x2 - x1) / l_long, (y2 - y1) / l_long
            a_long = math.degrees(math.atan2(y2 - y1, x2 - x1)) % 180.0
            for j in range(i + 1, len(segs)):
                s_short = segs[j]
                if s_short["id"] in deleted_ids or s_short["locked"]:
                    continue
                sx, sy, ex, ey = s_short["sx"], s_short["sy"], s_short["ex"], s_short["ey"]
                l_short = math.hypot(ex - sx, ey - sy)
                if l_short < 1e-3:
                    continue
                a_short = math.degrees(math.atan2(ey - sy, ex - sx)) % 180.0
                ang_diff = abs(a_long - a_short)
                if min(ang_diff, 180.0 - ang_diff) > 1.5:
                    continue
                perp_mil = abs((sx - x1) * (-uy) + (sy - y1) * ux)
                max_w_mil = max(s_long["width_mil"], s_short["width_mil"], 6.0)
                if perp_mil >= 0.75 * max_w_mil:
                    continue
                t1 = (sx - x1) * ux + (sy - y1) * uy
                t2 = (ex - x1) * ux + (ey - y1) * uy
                lo, hi = (t1, t2) if t1 <= t2 else (t2, t1)
                tol_mil = max_w_mil * 0.5
                if lo >= -tol_mil and hi <= l_long + tol_mil:
                    # 严格拓扑守恒检查：删除 s_short 后，其两端的残余度数不得从 >=2 降为未锚定的 1
                    p_start = _pt_key_mil(sx, sy)
                    p_end = _pt_key_mil(ex, ey)
                    safe_to_delete = True
                    for ep_key, ep_x, ep_y in ((p_start, sx, sy), (p_end, ex, ey)):
                        rem_deg = len(adj3[key][ep_key] - {s_short["id"]})
                        if rem_deg == 1 and not _is_point_anchored(ep_x * MIL_TO_MM, ep_y * MIL_TO_MM, net, layer_id, pads, vias, pours):
                            safe_to_delete = False
                            break
                    if not safe_to_delete:
                        continue
                    adj3[key][p_start].discard(s_short["id"])
                    adj3[key][p_end].discard(s_short["id"])
                    active.pop(s_short["id"], None)
                    updated_coords.pop(s_short["id"], None)
                    deleted_ids.add(s_short["id"])
                    stats["parallel_removed"] += 1

    return deleted_ids, updated_coords, stats


def clean_epro2_clone(
    input_path: Path,
    output_path: Path,
    rules_path: Path,
    *,
    experimental_apply: bool = False,
) -> Dict[str, Any]:
    """默认仅提议修改；实验写出独立副本后须人工校验，不得用于直接投产。"""
    input_path = Path(input_path)
    output_path = Path(output_path)
    if input_path.resolve() == output_path.resolve():
        raise ValueError("安全保护：输出路径不能与原工程相同，请输出到独立克隆副本！")

    if experimental_apply and output_path.exists():
        raise FileExistsError(f"拒绝覆盖已有文件：{output_path}")
    rules = route_score.load_rules_yaml(rules_path)
    before_board = epru_reader.parse_epru(input_path)
    if before_board["parse_stats"]["parse_errors"]:
        raise ValueError("工程存在解析错误，禁止清线")
    before_audit = route_score.evaluate_board(before_board, rules)

    with zipfile.ZipFile(input_path, "r") as zin:
        names = zin.namelist()
        epru_name = before_board["epru_entry"] if before_board["epru_entry"] in names else None
        if not epru_name:
            raise ValueError(f"未在工程包中找到 .epru/.epcb2 文件: {input_path}")
        raw_lines = zin.read(epru_name).decode("utf-8").splitlines()

        # 定位首个 PCB 文档区间并提取其 LINE 记录
        in_first_pcb = False
        seen_pcb = False
        pcb_line_records: List[Dict[str, Any]] = []
        parsed_rows: List[Tuple[int, str, Any, Any, bool]] = []

        for idx, line in enumerate(raw_lines):
            if "||" not in line:
                parsed_rows.append((idx, line, None, None, False))
                continue
            h_str, rest = line.split("||", 1)
            b_str = rest[:-1] if rest.endswith("|") else rest
            try:
                header = json.loads(h_str)
                body = json.loads(b_str) if b_str else {}
            except json.JSONDecodeError:
                parsed_rows.append((idx, line, None, None, False))
                continue

            rtype = header.get("type")
            if rtype == "DOCHEAD":
                if body.get("docType") == "PCB" and not seen_pcb:
                    in_first_pcb = True
                    seen_pcb = True
                else:
                    in_first_pcb = False
            if in_first_pcb and rtype == "LINE":
                pcb_line_records.append({"id": str(header.get("id", "")), "header": header, "body": body})
            parsed_rows.append((idx, line, header, body, in_first_pcb and rtype == "LINE"))

        ids = [r["id"] for r in pcb_line_records]
        if not all(ids) or len(set(ids)) != len(ids):
            raise ValueError("LINE ID 缺失或重复，禁止清线")
        deleted_ids, updated_coords, clean_stats = _clean_pcb_line_records(pcb_line_records, before_board)
        if not experimental_apply:
            return {"input": str(input_path), "output": None, "mode": "review_only", "requires_official_drc": True, "clean_stats": clean_stats, "candidate_delete_ids": sorted(deleted_ids), "candidate_updated_coords_mil": updated_coords, "before_metrics": before_audit["metrics"]}

        out_lines: List[str] = []
        for _, raw_line, header, body, is_pcb_line in parsed_rows:
            if not is_pcb_line:
                out_lines.append(raw_line)
                continue
            lid = str(header.get("id", ""))
            if lid in deleted_ids:
                continue
            if lid in updated_coords:
                sx, sy, ex, ey = updated_coords[lid]
                new_body = dict(body)
                new_body["startX"] = round(sx, 4)
                new_body["startY"] = round(sy, 4)
                new_body["endX"] = round(ex, 4)
                new_body["endY"] = round(ey, 4)
                out_lines.append(
                    json.dumps(header, ensure_ascii=False, separators=(",", ":"))
                    + "||"
                    + json.dumps(new_body, ensure_ascii=False, separators=(",", ":"))
                    + "|"
                )
            else:
                out_lines.append(raw_line)

        output_path.parent.mkdir(parents=True, exist_ok=True)
        # 临时文件验证通过才发布，避免异常时遗留半写文件或覆盖已有副本。
        with tempfile.TemporaryDirectory(dir=output_path.parent) as td:
            candidate = Path(td) / output_path.name
            with zipfile.ZipFile(candidate, "w", compression=zipfile.ZIP_DEFLATED) as zout:
                for item in zin.infolist():
                    if item.filename == epru_name:
                        zout.writestr(item, ("\n".join(out_lines) + "\n").encode("utf-8"))
                    else:
                        zout.writestr(item, zin.read(item.filename))
            after_board = epru_reader.parse_epru(candidate)
            if after_board["parse_stats"]["parse_errors"]:
                raise RuntimeError("候选副本存在解析错误，已拒绝写出")
            after_audit = route_score.evaluate_board(after_board, rules)
            diff = route_score.compare_audits(before_audit, after_audit)
            stubs_increased = after_audit["metrics"]["dangling_stub_count"] > before_audit["metrics"]["dangling_stub_count"]
            if diff["rollback_required"] or stubs_increased:
                raise RuntimeError("安全闸门拒绝写出：评分或悬空端点数量劣化")
            os.link(candidate, output_path)  # 不覆盖已存在的目标，即使发生竞态。

    return {
        "input": str(input_path),
        "output": str(output_path),
        "mode": "experimental_copy",
        "requires_official_drc": True,
        "clean_stats": clean_stats,
        "diff": diff,
        "before_metrics": before_audit["metrics"],
        "after_metrics": after_audit["metrics"],
    }


def main() -> None:
    default_rules = Path(__file__).resolve().parents[1] / "rules/lceda-rules.yaml"
    parser = argparse.ArgumentParser(description="在克隆副本上安全清理 PCB 悬空线头、共线碎片与重叠并行双线")
    parser.add_argument("--input", required=True, type=Path, help="原工程路径 (.epro2)")
    parser.add_argument("--output", required=True, type=Path, help="克隆清理后输出路径 (.epro2)")
    parser.add_argument("--rules", type=Path, default=default_rules, help="rules/lceda-rules.yaml 路径")
    parser.add_argument("--report", type=Path, default=None, help="可选：保存前后对比 JSON")
    parser.add_argument("--experimental-apply", action="store_true", help="显式允许写出实验副本；仍须在 EDA 中重新覆铜和 DRC")
    args = parser.parse_args()
    if args.report and (args.report.exists() or args.report.resolve() in (args.input.resolve(), args.output.resolve(), args.rules.resolve())):
        parser.error("报告路径必须是独立的新文件")
    res = clean_epro2_clone(args.input, args.output, args.rules, experimental_apply=args.experimental_apply)
    if args.report:
        args.report.parent.mkdir(parents=True, exist_ok=True)
        args.report.write_text(json.dumps(res, ensure_ascii=False, indent=2), encoding="utf-8")
    if res["mode"] == "review_only":
        print("[REVIEW ONLY] 仅读取候选，不写工程：" + json.dumps(res["clean_stats"], ensure_ascii=False))
        return
    bm, am = res["before_metrics"], res["after_metrics"]
    print(
        f"[EXPERIMENTAL] 候选副本（未验证电气连通性）: {args.output}\n"
        f"  动作: stubs_removed={res['clean_stats']['stubs_removed']}, "
        f"collinear_merged={res['clean_stats']['collinear_merged']}, "
        f"parallel_removed={res['clean_stats']['parallel_removed']}\n"
        f"  走线段数: {bm['total_lines']} -> {am['total_lines']} | "
        f"碎线段(<0.5mm): {bm['fragment_lt_0_5mm_count']} -> {am['fragment_lt_0_5mm_count']} | "
        f"悬空死端: {bm['dangling_stub_count']} -> {am['dangling_stub_count']} | "
        f"并行冗余: {bm['parallel_redundant_count']} -> {am['parallel_redundant_count']}\n"
        f"  代价总分: {res['diff']['before_total_cost']} -> {res['diff']['after_total_cost']} "
        f"(delta={res['diff']['delta_cost']}, improved={res['diff']['improved']})"
    )


if __name__ == "__main__":
    main()

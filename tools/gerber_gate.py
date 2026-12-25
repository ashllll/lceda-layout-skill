"""交付物闸门：Gerber 与原生工程一致性及 CAM DFM 工艺校验。

职责：
- 核对导出 Gerber 压缩包与原生工程 board.json 在板框尺寸、过孔数量与规格、
  器件数量（FlyingProbeTesting.json）及图层文件完整性等维度的一致性。
- 当压缩包含阻焊（GTS/GBS）、钢网（GTP/GBP）、丝印（GTO/GBO）与钻孔（DRL）时，
  执行 CAM 级 DFM 检查：通孔/顶针误开钢网（THT Paste）、大散热焊盘 >80% 整块开钢网、
  非塞孔过孔钻孔落入阻焊窗（Via-in-GTS/GBS 锡吸风险）及丝印压阻焊开窗（Silk-on-Mask）。
  支持 RoundRect 宏与 G02/G03 圆弧插值；安装 shapely 时做精确布尔多边形核验，未安装时优雅降级为纯标准库包围盒核验。
"""

from __future__ import annotations

import argparse
import json
import math
import re
import zipfile
from pathlib import Path
from typing import Any, Dict, List, Optional, Tuple

try:
    from shapely.geometry import LineString, Point, Polygon
    from shapely.ops import unary_union
    HAS_SHAPELY = True
except Exception:  # pragma: no cover - optional runtime enhancement
    HAS_SHAPELY = False


def _parse_gko_bbox_mm(gko_text: str) -> Optional[Dict[str, float]]:
    """从 Gerber_BoardOutlineLayer.GKO（FSLAX45Y45 / MOMM）提取板框外接矩形。"""
    scale = 1e-5  # 4.5 format in mm
    m_fmt = re.search(r"%FSLAX(\d)(\d)Y(\d)(\d)\*%", gko_text)
    if m_fmt:
        scale = 10 ** (-int(m_fmt.group(2)))
    unit_mult = 25.4 if "%MOIN*%" in gko_text else 1.0

    xs: List[float] = []
    ys: List[float] = []
    cur_x: Optional[float] = None
    cur_y: Optional[float] = None
    for line in gko_text.splitlines():
        if line.startswith(("G04", "%")):
            continue
        mx = re.search(r"X(-?\d+)", line)
        my = re.search(r"Y(-?\d+)", line)
        if mx:
            cur_x = int(mx.group(1)) * scale * unit_mult
        if my:
            cur_y = int(my.group(1)) * scale * unit_mult
        if (mx or my) and cur_x is not None and cur_y is not None:
            xs.append(cur_x)
            ys.append(cur_y)
    if not xs or not ys:
        return None
    return {
        "width_mm": round(max(xs) - min(xs), 3),
        "height_mm": round(max(ys) - min(ys), 3),
    }


def _parse_drl_coord_val(raw: str, int_scale: float, unit_mult: float) -> float:
    if "." in raw:
        return float(raw) * unit_mult
    return int(raw) * int_scale * unit_mult


def _parse_drl_hits(drl_text: str) -> Dict[str, Any]:
    """解析 Excellon 钻孔文件，返回各刀具孔径（mm）、钻孔总数及孔位坐标列表。"""
    unit_mult = 25.4 if "INCH" in drl_text.upper() else 1.0
    int_scale = 1e-3 if unit_mult == 1.0 else 1e-4
    m_ff = re.search(r"FILE_FORMAT=(\d+):(\d+)", drl_text)
    if m_ff:
        int_scale = 10 ** (-int(m_ff.group(2)))
    else:
        m_zeros = re.search(r"(?:METRIC|INCH),[LT]Z,0+\.(0+)", drl_text)
        if m_zeros:
            int_scale = 10 ** (-len(m_zeros.group(1)))

    tools: Dict[str, float] = {}
    hits: Dict[str, int] = {}
    coords: List[Tuple[float, float, float]] = []
    cur_tool: Optional[str] = None
    cur_x = 0.0
    cur_y = 0.0
    for raw in drl_text.splitlines():
        line = raw.strip()
        if not line or line.startswith(";"):
            continue
        mt = re.match(r"^(T\d+)C([\d.]+)", line)
        if mt:
            tools[mt.group(1)] = round(float(mt.group(2)) * unit_mult, 4)
            hits[mt.group(1)] = 0
            continue
        ms = re.match(r"^(T\d+)$", line)
        if ms and ms.group(1) in tools:
            cur_tool = ms.group(1)
            continue
        if cur_tool and (line.startswith("X") or line.startswith("Y")):
            mx = re.search(r"X([+-]?[\d.]+)", line)
            my = re.search(r"Y([+-]?[\d.]+)", line)
            if mx:
                cur_x = _parse_drl_coord_val(mx.group(1), int_scale, unit_mult)
            if my:
                cur_y = _parse_drl_coord_val(my.group(1), int_scale, unit_mult)
            hits[cur_tool] = hits.get(cur_tool, 0) + 1
            coords.append((round(cur_x, 4), round(cur_y, 4), tools[cur_tool]))
    return {
        "total_hits": sum(hits.values()),
        "by_tool_mm": {f"{tools[t]}mm": c for t, c in hits.items() if c > 0},
        "coords_mm": coords,
    }


def _arc_points(
    x0: float,
    y0: float,
    x1: float,
    y1: float,
    i_off: float,
    j_off: float,
    cw: bool,
    steps: int = 24,
) -> List[Tuple[float, float]]:
    cx = x0 + i_off
    cy = y0 + j_off
    r = math.hypot(x0 - cx, y0 - cy)
    if r < 1e-6:
        return [(x0, y0), (x1, y1)]
    a0 = math.atan2(y0 - cy, x0 - cx)
    a1 = math.atan2(y1 - cy, x1 - cx)
    if math.hypot(x1 - x0, y1 - y0) < 1e-6 and (abs(i_off) > 1e-6 or abs(j_off) > 1e-6):
        sweep = -2.0 * math.pi if cw else 2.0 * math.pi
    elif cw:
        sweep = a1 - a0
        if sweep >= 0:
            sweep -= 2.0 * math.pi
    else:
        sweep = a1 - a0
        if sweep <= 0:
            sweep += 2.0 * math.pi
    n = max(4, int(abs(sweep) / (2.0 * math.pi) * steps) + 2)
    return [(cx + r * math.cos(a0 + sweep * k / n), cy + r * math.sin(a0 + sweep * k / n)) for k in range(n + 1)]


def _bbox_overlap(a: Tuple[float, float, float, float], b: Tuple[float, float, float, float]) -> bool:
    return not (a[2] < b[0] or b[2] < a[0] or a[3] < b[1] or b[3] < a[1])


def _bbox_area_overlap(a: Tuple[float, float, float, float], b: Tuple[float, float, float, float]) -> float:
    ox = max(0.0, min(a[2], b[2]) - max(a[0], b[0]))
    oy = max(0.0, min(a[3], b[3]) - max(a[1], b[1]))
    return ox * oy


def _parse_gerber_layer(gerber_text: str) -> Dict[str, Any]:
    """解析 RS-274X 图层（含 C/R/O/P/RoundRect 闪焊、D01 直线与 G02/G03 圆弧描边、G36/G37 填充区与极性）。"""
    scale_x = 1e-5
    scale_y = 1e-5
    m_fmt = re.search(r"%FSLAX(\d)(\d)Y(\d)(\d)\*%", gerber_text)
    if m_fmt:
        scale_x = 10 ** (-int(m_fmt.group(2)))
        scale_y = 10 ** (-int(m_fmt.group(4)))
    unit_mult = 25.4 if "%MOIN*%" in gerber_text else 1.0

    apertures: Dict[str, Dict[str, Any]] = {}
    for m_ad in re.finditer(r"%ADD(\d+)([A-Za-z_][A-Za-z0-9_]*)(?:,([^*]+))?\*%", gerber_text):
        code = f"D{m_ad.group(1)}"
        kind = m_ad.group(2)
        params = [float(p) * unit_mult for p in (m_ad.group(3) or "").split("X") if p.strip()]
        apertures[code] = {"kind": kind, "params": params}

    bboxes: List[Tuple[float, float, float, float]] = []
    dark_polys: List[Any] = []
    polarity = "dark"

    def _add_geom(poly_obj: Any, bb: Tuple[float, float, float, float]) -> None:
        if polarity == "dark":
            bboxes.append(bb)
            if HAS_SHAPELY and poly_obj is not None and not poly_obj.is_empty:
                dark_polys.append(poly_obj)
        elif HAS_SHAPELY and poly_obj is not None and dark_polys:
            merged = unary_union(dark_polys).difference(poly_obj)
            dark_polys.clear()
            if not merged.is_empty:
                dark_polys.append(merged)

    def _flash_aperture(ap: Dict[str, Any], cx: float, cy: float) -> Tuple[Any, Tuple[float, float, float, float]]:
        kind = ap["kind"]
        ps = ap["params"]
        if kind == "C" and ps:
            r = max(0.0, ps[0] * 0.5)
            poly = Point(cx, cy).buffer(r, quad_segs=16) if HAS_SHAPELY and r > 0 else None
            return poly, (cx - r, cy - r, cx + r, cy + r)
        if kind in ("R", "O") and len(ps) >= 2:
            hw, hh = ps[0] * 0.5, ps[1] * 0.5
            bb = (cx - hw, cy - hh, cx + hw, cy + hh)
            if not HAS_SHAPELY:
                return None, bb
            if kind == "O":
                if hw >= hh and hh > 0:
                    dx = hw - hh
                    poly = LineString([(cx - dx, cy), (cx + dx, cy)]).buffer(hh, cap_style=1)
                elif hh > 0:
                    dy = hh - hw
                    poly = LineString([(cx, cy - dy), (cx, cy + dy)]).buffer(hw, cap_style=1)
                else:
                    poly = None
            else:
                poly = Polygon([(bb[0], bb[1]), (bb[2], bb[1]), (bb[2], bb[3]), (bb[0], bb[3])])
            return poly, bb
        if kind == "RoundRect" and len(ps) >= 5:
            # EasyEDA Pro RoundRect: $1=corner_radius, ($2,$3), ($4,$5), (-$2,-$3), (-$4,-$5)
            cr = max(0.0, ps[0])
            pts = [
                (cx + ps[1], cy + ps[2]),
                (cx + ps[3], cy + ps[4]),
                (cx - ps[1], cy - ps[2]),
                (cx - ps[3], cy - ps[4]),
            ]
            xs = [p[0] for p in pts]
            ys = [p[1] for p in pts]
            bb = (min(xs) - cr, min(ys) - cr, max(xs) + cr, max(ys) + cr)
            if not HAS_SHAPELY:
                return None, bb
            base = Polygon(pts).convex_hull
            poly = base.buffer(cr, quad_segs=12) if cr > 0 else base
            return poly, bb
        r = max(0.05, (ps[0] * 0.5) if ps else 0.05)
        poly = Point(cx, cy).buffer(r, quad_segs=12) if HAS_SHAPELY else None
        return poly, (cx - r, cy - r, cx + r, cy + r)

    cur_x = 0.0
    cur_y = 0.0
    cur_ap: Optional[str] = None
    interp = "G01"
    in_region = False
    reg_pts: List[Tuple[float, float]] = []

    for raw in gerber_text.splitlines():
        line = raw.strip()
        if not line or line.startswith("G04"):
            continue
        if line.startswith("%LP"):
            if "LPC" in line:
                polarity = "clear"
            elif "LPD" in line:
                polarity = "dark"
            continue
        if line.startswith("%"):
            continue
        for stmt in line.split("*"):
            stmt = stmt.strip()
            if not stmt:
                continue
            if stmt == "G36":
                in_region = True
                reg_pts = []
                continue
            if stmt == "G37":
                if len(reg_pts) >= 3:
                    xs = [p[0] for p in reg_pts]
                    ys = [p[1] for p in reg_pts]
                    bb = (min(xs), min(ys), max(xs), max(ys))
                    poly = Polygon(reg_pts).buffer(0) if HAS_SHAPELY else None
                    _add_geom(poly, bb)
                in_region = False
                reg_pts = []
                continue
            if "G01" in stmt:
                interp = "G01"
            elif "G02" in stmt:
                interp = "G02"
            elif "G03" in stmt:
                interp = "G03"

            m_sel = re.fullmatch(r"(?:G54)?(D[1-9]\d+)", stmt)
            if m_sel:
                cur_ap = m_sel.group(1)
                continue

            mx = re.search(r"X([+-]?\d+)", stmt)
            my = re.search(r"Y([+-]?\d+)", stmt)
            mi = re.search(r"I([+-]?\d+)", stmt)
            mj = re.search(r"J([+-]?\d+)", stmt)
            md = re.search(r"D0?([123])$", stmt)

            nx = int(mx.group(1)) * scale_x * unit_mult if mx else cur_x
            ny = int(my.group(1)) * scale_y * unit_mult if my else cur_y
            ioff = int(mi.group(1)) * scale_x * unit_mult if mi else 0.0
            joff = int(mj.group(1)) * scale_y * unit_mult if mj else 0.0
            dcode = md.group(1) if md else None

            if dcode == "2":
                cur_x, cur_y = nx, ny
                if in_region:
                    if len(reg_pts) >= 3:
                        xs = [p[0] for p in reg_pts]
                        ys = [p[1] for p in reg_pts]
                        bb = (min(xs), min(ys), max(xs), max(ys))
                        poly = Polygon(reg_pts).buffer(0) if HAS_SHAPELY else None
                        _add_geom(poly, bb)
                    reg_pts = [(cur_x, cur_y)]
            elif dcode == "1":
                if interp in ("G02", "G03"):
                    pts = _arc_points(cur_x, cur_y, nx, ny, ioff, joff, cw=(interp == "G02"))
                else:
                    pts = [(cur_x, cur_y), (nx, ny)]
                if in_region:
                    if not reg_pts:
                        reg_pts.append((cur_x, cur_y))
                    reg_pts.extend(pts[1:])
                elif cur_ap and cur_ap in apertures:
                    ap = apertures[cur_ap]
                    w = ap["params"][0] if ap["params"] else 0.0
                    r = max(0.0, w * 0.5)
                    xs = [p[0] for p in pts]
                    ys = [p[1] for p in pts]
                    bb = (min(xs) - r, min(ys) - r, max(xs) + r, max(ys) + r)
                    poly = None
                    if HAS_SHAPELY and len(pts) >= 2:
                        ls = LineString(pts)
                        poly = ls.buffer(r, cap_style=1, join_style=1) if r > 0 else None
                    _add_geom(poly, bb)
                cur_x, cur_y = nx, ny
            elif dcode == "3":
                cur_x, cur_y = nx, ny
                if cur_ap and cur_ap in apertures:
                    poly, bb = _flash_aperture(apertures[cur_ap], cur_x, cur_y)
                    _add_geom(poly, bb)

    union_geom = unary_union(dark_polys) if (HAS_SHAPELY and dark_polys) else None
    return {"bboxes": bboxes, "geom": union_geom}


def _inspect_cam_dfm(
    board: Dict[str, Any],
    zf: zipfile.ZipFile,
    names: List[str],
    via_info: Dict[str, Any],
) -> Dict[str, Any]:
    """对 Gerber 钢网、阻焊、丝印与钻孔层执行 CAM 级 DFM 检查。"""
    def _find_layer(ext: str) -> Optional[str]:
        return next((n for n in names if n.lower().endswith(ext)), None)

    gtp_name = _find_layer(".gtp")
    gbp_name = _find_layer(".gbp")
    gts_name = _find_layer(".gts")
    gbs_name = _find_layer(".gbs")
    gto_name = _find_layer(".gto")
    gbo_name = _find_layer(".gbo")
    pth_drl_name = next(
        (n for n in names if n.lower().endswith(".drl") and "via" not in n.lower() and "npth" not in n.lower()),
        None,
    )

    layers_present = [n for n in (gtp_name, gbp_name, gts_name, gbs_name, gto_name, gbo_name, pth_drl_name) if n]
    if not layers_present:
        return {
            "available": False,
            "engine": "shapely" if HAS_SHAPELY else "stdlib_bbox",
            "passed": True,
            "tht_paste_hits": [],
            "ep_solid_paste_warnings": [],
            "via_drill_in_solder_mask": [],
            "silkscreen_on_solder_mask": {"gto_on_gts_area_mm2": 0.0, "gbo_on_gbs_area_mm2": 0.0},
        }

    parsed: Dict[str, Dict[str, Any]] = {}
    for key, fname in (
        ("gtp", gtp_name),
        ("gbp", gbp_name),
        ("gts", gts_name),
        ("gbs", gbs_name),
        ("gto", gto_name),
        ("gbo", gbo_name),
    ):
        if fname:
            parsed[key] = _parse_gerber_layer(zf.read(fname).decode("utf-8", errors="replace"))

    # 1. 提取纯通孔器件钻孔（从合并 PTH_Through.DRL 中扣除 Via.DRL 重叠孔位；若无 DRL 则回退 board["pads"]）
    via_coord_set = {(round(x, 3), round(y, 3)) for x, y, _ in via_info.get("coords_mm", [])}
    tht_holes: List[Tuple[float, float, float, str]] = []
    if pth_drl_name:
        pth_info = _parse_drl_hits(zf.read(pth_drl_name).decode("utf-8", errors="replace"))
        for x, y, dia in pth_info["coords_mm"]:
            if (round(x, 3), round(y, 3)) not in via_coord_set:
                tht_holes.append((x, y, dia, "DRL"))
    else:
        for pd in board.get("pads", []):
            if str(pd.get("pad_type", "")).upper() == "THT" and float(pd.get("hole_mm", 0.0)) > 0:
                tht_holes.append((
                    float(pd["x_mm"]),
                    float(pd["y_mm"]),
                    float(pd["hole_mm"]),
                    f"{pd.get('designator', '')}.{pd.get('pad_num', '')}",
                ))

    tht_paste_hits: List[Dict[str, Any]] = []
    for side_key, side_label in (("gtp", "TopPaste"), ("gbp", "BottomPaste")):
        if side_key not in parsed:
            continue
        layer_obj = parsed[side_key]
        for hx, hy, hdia, ref in tht_holes:
            hr = max(0.05, hdia * 0.5)
            hbb = (hx - hr, hy - hr, hx + hr, hy + hr)
            hit = False
            if HAS_SHAPELY and layer_obj["geom"] is not None:
                hit = layer_obj["geom"].intersects(Point(hx, hy).buffer(hr))
            else:
                hit = any(_bbox_overlap(hbb, bb) for bb in layer_obj["bboxes"])
            if hit:
                tht_paste_hits.append({
                    "layer": side_label,
                    "xy_mm": [round(hx, 3), round(hy, 3)],
                    "hole_mm": round(hdia, 3),
                    "ref": ref,
                })

    # 2. 大面积 IC 裸露散热焊盘（EP/0 或多引脚 U* 芯片 >=2.0 mm² 且长宽 >=1.4 mm）>80% 整块钢网开口告警
    comp_pad_counts: Dict[str, int] = {}
    for pd in board.get("pads", []):
        des_key = str(pd.get("component_id") or pd.get("designator") or "")
        if des_key:
            comp_pad_counts[des_key] = comp_pad_counts.get(des_key, 0) + 1

    ep_solid_paste_warnings: List[Dict[str, Any]] = []
    for pd in board.get("pads", []):
        if str(pd.get("pad_type", "")).upper() != "SMD":
            continue
        des = str(pd.get("designator", "") or "")
        pnum = str(pd.get("pad_num", "") or "").upper()
        des_key = str(pd.get("component_id") or des)
        is_ic_ep = pnum in {"EP", "0", "TAB", "THERMAL"} or (
            bool(re.match(r"^U\d+", des, re.IGNORECASE)) and comp_pad_counts.get(des_key, 0) >= 3
        )
        if not is_ic_ep:
            continue
        pw = float(pd.get("width_mm", 0.0))
        ph = float(pd.get("height_mm", 0.0))
        p_area = pw * ph
        if pw < 1.4 or ph < 1.4 or p_area < 2.0:
            continue
        lid = int(pd.get("layer_id", 1))
        side_key = "gbp" if lid == 2 else "gtp"
        if side_key not in parsed:
            continue
        px, py = float(pd["x_mm"]), float(pd["y_mm"])
        ang = math.radians(float(pd.get("angle_deg", 0.0)))
        ca, sa = math.cos(ang), math.sin(ang)
        hw, hh = pw * 0.5, ph * 0.5
        corners = [
            (px + dx * ca - dy * sa, py + dx * sa + dy * ca)
            for dx, dy in ((-hw, -hh), (hw, -hh), (hw, hh), (-hw, hh))
        ]
        xs = [c[0] for c in corners]
        ys = [c[1] for c in corners]
        pbb = (min(xs), min(ys), max(xs), max(ys))
        layer_obj = parsed[side_key]
        if HAS_SHAPELY:
            if layer_obj["geom"] is None:
                paste_area = 0.0
            else:
                paste_area = Polygon(corners).intersection(layer_obj["geom"]).area
        else:
            paste_area = min(p_area, sum(_bbox_area_overlap(pbb, bb) for bb in layer_obj["bboxes"]))
        ratio = paste_area / p_area if p_area > 0 else 0.0
        if ratio > 0.80:
            ep_solid_paste_warnings.append({
                "designator": pd.get("designator", ""),
                "pad_num": pd.get("pad_num", ""),
                "layer": "BottomPaste" if lid == 2 else "TopPaste",
                "pad_area_mm2": round(p_area, 3),
                "paste_ratio": round(ratio, 3),
            })

    # 3. 非塞孔过孔钻孔落入阻焊开窗（Via-in-GTS/GBS）
    fab = board.get("fabrication", {})
    approved_ids = set(fab.get("resin_plugged_via_ids", [])) if isinstance(fab, dict) and isinstance(fab.get("resin_plugged_via_ids"), list) else set()
    approved_xy = {
        (round(float(v["x_mm"]), 3), round(float(v["y_mm"]), 3))
        for v in board.get("vias", [])
        if v.get("id") in approved_ids
    }
    via_drill_sources = via_info.get("coords_mm") or [
        (float(v["x_mm"]), float(v["y_mm"]), float(v.get("hole_mm", 0.3)))
        for v in board.get("vias", [])
    ]
    via_drill_in_solder_mask: List[Dict[str, Any]] = []
    for side_key, side_label in (("gts", "TopSolder"), ("gbs", "BottomSolder")):
        if side_key not in parsed:
            continue
        layer_obj = parsed[side_key]
        for vx, vy, vdia in via_drill_sources:
            if (round(vx, 3), round(vy, 3)) in approved_xy:
                continue
            vr = max(0.03, vdia * 0.5 - 0.005)
            vbb = (vx - vr, vy - vr, vx + vr, vy + vr)
            hit = False
            if HAS_SHAPELY and layer_obj["geom"] is not None:
                hit = layer_obj["geom"].intersects(Point(vx, vy).buffer(vr))
            else:
                hit = any(_bbox_overlap(vbb, bb) for bb in layer_obj["bboxes"])
            if hit:
                via_drill_in_solder_mask.append({
                    "layer": side_label,
                    "xy_mm": [round(vx, 3), round(vy, 3)],
                    "hole_mm": round(vdia, 3),
                })

    # 4. 丝印压阻焊开窗（统计全板 CAM 自动裁切面积，并精确拦截文字/位号丝印压阻焊开窗）
    def _overlap_area(k1: str, k2: str) -> float:
        if k1 not in parsed or k2 not in parsed:
            return 0.0
        o1, o2 = parsed[k1], parsed[k2]
        if HAS_SHAPELY:
            if o1["geom"] is None or o2["geom"] is None:
                return 0.0
            return round(float(o1["geom"].intersection(o2["geom"]).area), 4)
        return round(sum(_bbox_area_overlap(a, b) for a in o1["bboxes"] for b in o2["bboxes"]), 4)

    gto_on_gts = _overlap_area("gto", "gts")
    gbo_on_gbs = _overlap_area("gbo", "gbs")

    text_on_mask_hits: List[Dict[str, Any]] = []
    for item_kind, items_list, text_key in (
        ("STRING", board.get("strings", []), "text"),
        ("DESIGNATOR", board.get("designator_attrs", []), "value"),
    ):
        for sk in items_list:
            lid_sk = int(sk.get("layer_id", 0))
            if lid_sk not in (3, 4):
                continue
            silk_key, mask_key = ("gto", "gts") if lid_sk == 3 else ("gbo", "gbs")
            if silk_key not in parsed or mask_key not in parsed:
                continue
            txt = str(sk.get(text_key, "") or "").strip()
            if not txt:
                continue
            tx = float(sk.get("x_mm", 0.0))
            ty = float(sk.get("y_mm", 0.0))
            h_mm = max(0.8, float(sk.get("height_mm", 1.0)) or 1.0)
            # 校验文本锚点周边实渲染笔画是否落入阻焊窗
            r_probe = h_mm * 0.45
            tbb = (tx - r_probe, ty - r_probe, tx + r_probe, ty + r_probe)
            hit = False
            if HAS_SHAPELY:
                sg = parsed[silk_key]["geom"]
                mg = parsed[mask_key]["geom"]
                if sg is not None and mg is not None:
                    probe = Polygon([(tbb[0], tbb[1]), (tbb[2], tbb[1]), (tbb[2], tbb[3]), (tbb[0], tbb[3])])
                    clipped = probe.intersection(sg).intersection(mg)
                    hit = not clipped.is_empty and clipped.area > 0.005
            else:
                hit = any(_bbox_overlap(tbb, mb) for mb in parsed[mask_key]["bboxes"])
            if hit:
                text_on_mask_hits.append({
                    "kind": item_kind,
                    "text": txt,
                    "layer": "TopSilk" if lid_sk == 3 else "BottomSilk",
                    "xy_mm": [round(tx, 3), round(ty, 3)],
                })

    dfm_passed = (
        len(tht_paste_hits) == 0
        and len(ep_solid_paste_warnings) == 0
        and len(via_drill_in_solder_mask) == 0
        and len(text_on_mask_hits) == 0
    )
    return {
        "available": True,
        "engine": "shapely" if HAS_SHAPELY else "stdlib_bbox",
        "passed": dfm_passed,
        "tht_paste_hit_count": len(tht_paste_hits),
        "tht_paste_hits": tht_paste_hits[:30],
        "ep_solid_paste_warning_count": len(ep_solid_paste_warnings),
        "ep_solid_paste_warnings": ep_solid_paste_warnings[:20],
        "via_drill_in_solder_mask_count": len(via_drill_in_solder_mask),
        "via_drill_in_solder_mask": via_drill_in_solder_mask[:30],
        "text_on_solder_mask_count": len(text_on_mask_hits),
        "text_on_solder_mask_hits": text_on_mask_hits[:30],
        "silkscreen_on_solder_mask": {
            "gto_on_gts_area_mm2": gto_on_gts,
            "gbo_on_gbs_area_mm2": gbo_on_gbs,
        },
    }


def verify_gerber_consistency(
    board_json_path: Path,
    gerber_zip_path: Path,
    strict_dfm: bool = False,
) -> Dict[str, Any]:
    """校验 Gerber 压缩包与原生工程图模型的一致性及 CAM DFM 指标。"""
    board = json.loads(Path(board_json_path).read_text(encoding="utf-8"))
    board_outline = board.get("board_outline_mm") or {}
    board_via_count = int(board["summary"]["via_count"])
    board_comp_count = int(board["summary"]["component_count"])

    with zipfile.ZipFile(gerber_zip_path, "r") as zf:
        names = zf.namelist()
        gko_name = next((n for n in names if n.lower().endswith(".gko")), None)
        via_drl = next((n for n in names if "via.drl" in n.lower()), None)
        fpt_name = next((n for n in names if n.lower() == "flyingprobetesting.json"), None)

        gko_bbox = _parse_gko_bbox_mm(zf.read(gko_name).decode("utf-8", errors="replace")) if gko_name else None
        via_info = _parse_drl_hits(zf.read(via_drl).decode("utf-8", errors="replace")) if via_drl else {"total_hits": 0, "by_tool_mm": {}, "coords_mm": []}
        fpt_comp_count: Optional[int] = None
        fpt_designators: set[str] = set()
        fpt_named_rows = 0
        if fpt_name:
            fpt_data = json.loads(zf.read(fpt_name).decode("utf-8", errors="replace"))
            comp_sec = fpt_data.get("components", {})
            fpt_rows = comp_sec.get("rows", [])
            fpt_fields = comp_sec.get("fields", [])
            fpt_comp_count = len(fpt_rows)
            name_idx = fpt_fields.index("COMPONENT_NAME") if "COMPONENT_NAME" in fpt_fields else (1 if fpt_rows and len(fpt_rows[0]) > 1 else 0)
            for row in fpt_rows:
                if isinstance(row, list) and len(row) > name_idx and row[name_idx]:
                    name = str(row[name_idx]).strip()
                    if name:
                        fpt_named_rows += 1
                        fpt_designators.add(name)

        copper_layers = [n for n in names if n.lower().endswith((".gtl", ".gbl", ".g1", ".g2", ".g3", ".g4"))]
        cam_dfm = _inspect_cam_dfm(board, zf, names, via_info)

    outline_ok = False
    if gko_bbox and board_outline:
        dw = abs(gko_bbox["width_mm"] - float(board_outline["width_mm"]))
        dh = abs(gko_bbox["height_mm"] - float(board_outline["height_mm"]))
        outline_ok = dw <= 0.1 and dh <= 0.1

    via_ok = via_info["total_hits"] == board_via_count
    board_designators = {str(c.get("designator", "")).strip() for c in board.get("components", []) if c.get("designator")}
    missing_in_gerber: List[str] = []
    extra_standalone_pads: List[str] = []
    if fpt_comp_count is None:
        comp_ok = True
    elif board_designators and fpt_designators:
        missing_in_gerber = sorted(board_designators - fpt_designators)
        extras = sorted(fpt_designators - board_designators)
        extra_standalone_pads = [x for x in extras if re.match(r"^PAD\d+$", x, re.IGNORECASE)]
        unexpected_extras = [x for x in extras if x not in extra_standalone_pads]
        comp_ok = (len(missing_in_gerber) == 0) and (len(unexpected_extras) == 0) and len(board_designators) == board_comp_count and len(fpt_designators) == fpt_named_rows == fpt_comp_count
    else:
        comp_ok = fpt_comp_count == board_comp_count

    base_passed = bool(outline_ok and via_ok and comp_ok)
    passed = bool(base_passed and cam_dfm["passed"]) if strict_dfm else base_passed

    return {
        "board_source": board.get("source_file"),
        "gerber_source": Path(gerber_zip_path).name,
        "strict_dfm": strict_dfm,
        "passed": passed,
        "checks": {
            "board_outline": {
                "passed": outline_ok,
                "board_mm": [board_outline.get("width_mm"), board_outline.get("height_mm")],
                "gerber_gko_mm": [gko_bbox["width_mm"], gko_bbox["height_mm"]] if gko_bbox else None,
            },
            "via_drills": {
                "passed": via_ok,
                "board_via_count": board_via_count,
                "gerber_via_drl_hits": via_info["total_hits"],
                "gerber_via_tools_mm": via_info["by_tool_mm"],
            },
            "components": {
                "passed": comp_ok,
                "board_component_count": board_comp_count,
                "flying_probe_component_count": fpt_comp_count,
                "missing_in_gerber": missing_in_gerber,
                "ignored_standalone_pads": extra_standalone_pads,
                "identity_verified": bool(fpt_comp_count is not None and board_designators and fpt_designators and comp_ok),
            },
            "cam_dfm": cam_dfm,
            "copper_layer_files": sorted(copper_layers),
        },
    }


def main() -> int:
    parser = argparse.ArgumentParser(description="校验 Gerber 压缩包与原生工程 board.json 的一致性及 CAM DFM")
    parser.add_argument("--board", required=True, type=Path, help="输入 board.json 路径")
    parser.add_argument("--gerber", required=True, type=Path, help="输入 Gerber zip 路径")
    parser.add_argument("--output", required=True, type=Path, help="输出一致性校验报告路径")
    parser.add_argument("--strict-dfm", action="store_true", help="将 CAM DFM 检查（通孔钢网/EP整块钢网/过孔落入阻焊窗/丝印压阻焊）纳入退出码门禁")
    args = parser.parse_args()

    report = verify_gerber_consistency(args.board, args.gerber, strict_dfm=args.strict_dfm)
    args.output.parent.mkdir(parents=True, exist_ok=True)
    args.output.write_text(json.dumps(report, ensure_ascii=False, indent=2), encoding="utf-8")
    passed = report["passed"]
    status = "OK" if passed else "FAIL"
    print(f"[{status}] Gerber 一致性校验: passed={report['passed']} checks={json.dumps(report['checks'], ensure_ascii=False)}")
    return 0 if passed else 1


if __name__ == "__main__":
    raise SystemExit(main())

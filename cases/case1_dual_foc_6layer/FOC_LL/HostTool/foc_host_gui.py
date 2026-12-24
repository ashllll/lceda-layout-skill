"""FOC_LL Studio — Dual-axis FOC console built with Apple Design Skill tokens & HIG conventions.

适配硬件: STM32G474RBT6 + 2x DRV8313RHHR + 4x INA181A2 (G=50) + 0.03 Ω (±1.10A) + 2x AS5600 (I2C1/I2C3)
适配电机: 东兴威 C2208 (120KV, 7PP, Rs=10.6Ω, Ls=5.3mH, ψf=0.006563Wb)
存储方式: STM32G474 内部 Flash 末 3 页 (0x0801D000, 12 KB, 单 Bank 4 KB/页)
通信协议: WinUSB Bulk (0xCAFE:0x40A4) — Host 50Hz / Config / VOFA+ 1kHz JustFloat
"""

from __future__ import annotations

import csv
import math
import sys
import tempfile
import time
from collections import deque
from pathlib import Path
from typing import Dict, List

import matplotlib
import numpy as np

matplotlib.use("Qt5Agg")
matplotlib.rcParams["axes.unicode_minus"] = False
matplotlib.rcParams["font.sans-serif"] = ["Microsoft YaHei UI", "Microsoft YaHei", "Segoe UI", "DejaVu Sans"]

from matplotlib.backends.backend_qt5agg import FigureCanvasQTAgg as FigureCanvas
from matplotlib.figure import Figure
from PyQt5.QtCore import QPointF, QRectF, Qt, QTimer
from PyQt5.QtGui import (
    QColor,
    QFont,
    QKeySequence,
    QPainter,
    QPen,
    QPixmap,
    QPolygonF,
)
from PyQt5.QtWidgets import (
    QAction,
    QActionGroup,
    QApplication,
    QButtonGroup,
    QCheckBox,
    QComboBox,
    QDoubleSpinBox,
    QFileDialog,
    QFormLayout,
    QFrame,
    QGraphicsDropShadowEffect,
    QGridLayout,
    QHBoxLayout,
    QLabel,
    QLineEdit,
    QMainWindow,
    QMessageBox,
    QPlainTextEdit,
    QPushButton,
    QSizePolicy,
    QSlider,
    QSpinBox,
    QStackedWidget,
    QVBoxLayout,
    QWidget,
)

from foc_protocol import (
    C2208_PRESET,
    MODE_NAMES,
    VOFA_CHANNEL_NAMES,
    AxisTelemetry,
    FocLink,
    VofaFrame,
    decode_faults,
    parse_kv_tokens,
)

# ==================== Design Tokens (dickwu/apple-design-skill) ====================
# All text/background pairs verified >= 4.5:1 (WCAG AA / Apple Design Skill stricter floor).
# Note: systemBlue #007AFF on white is only 4.02:1 — reserved for focus rings, sliders & traces.
# Prominent fills use #0071EC (4.59:1), #1E7E34 (5.14:1), #C92A2A (5.46:1).
LIGHT_TOKENS: Dict[str, str] = {
    "bg_grouped": "#F2F2F7",
    "bg_cell": "#FFFFFF",
    "bg_toolbar": "#FAFAFC",
    "bg_elevated": "#F2F2F7",
    "bg_field": "#E8E8ED",
    "bg_log": "#F7F7FA",
    "label": "#000000",
    "label_2": "#636368",       # >= 5.35:1 on #F2F2F7, 5.97:1 on #FFFFFF
    "label_3": "#6D6D74",       # rgba(60,60,67,0.73) equivalent on #F2F2F7 (4.60:1)
    "separator": "#E0E0E6",
    "separator_soft": "#ECECF0",
    "fill_2": "#E8E8ED",
    "fill_hover": "#DCDCE3",
    "fill_press": "#D0D0D8",
    "seg_track": "#E5E5EA",
    "seg_sel": "#FFFFFF",
    "seg_border": "#D6D6DC",
    "accent": "#007AFF",        # focus ring, slider, chart trace only
    "accent_fill": "#0071EC",   # white text: 4.59:1
    "accent_hover": "#0062CC",
    "accent_press": "#0051A8",
    "accent_text": "#0062CE",   # white: 5.77:1, #F2F2F7: 5.17:1, tint: 5.07:1
    "accent_tint": "#E8F1FD",
    "accent_tint_border": "#C5DDFC",
    "m1_text": "#A34E00",       # #F2F2F7: 5.16:1
    "m1_accent": "#C96A00",
    "green_fill": "#1E7E34",    # white text: 5.14:1
    "green_hover": "#18662A",
    "green_press": "#135222",
    "green_text": "#166534",    # tint: 6.32:1
    "green_tint": "#E6F5EA",
    "green_border": "#C2E6CC",
    "red_fill": "#C92A2A",      # white text: 5.46:1
    "red_hover": "#AD2222",
    "red_press": "#8F1C1C",
    "red_text": "#B42318",      # tint: 5.76:1
    "red_tint": "#FDECEC",
    "red_border": "#F5C6C4",
    "amber_text": "#9A4B00",    # tint: 5.63:1
    "amber_tint": "#FFF2DF",
    "amber_border": "#F2D2A2",
    "grid_y": "#ECECF0",
    "grid_x": "#F2F2F7",
    "spine_left": "#E0E0E6",
    "spine_bot": "#C7C7CC",
    "scroll_thumb": "#C7C7CC",
    "emblem_bg": "#F2F2F7",
    "emblem_border": "#DCDCE2",
    "emblem_stroke": "#0062CE",
    "emblem_stroke2": "#C96A00",
    "shadow_alpha": "11",
    "is_dark": "0",
}

DARK_TOKENS: Dict[str, str] = {
    "bg_grouped": "#000000",
    "bg_cell": "#1C1C1E",
    "bg_toolbar": "#161618",
    "bg_elevated": "#2C2C2E",
    "bg_field": "#2C2C2E",
    "bg_log": "#141416",
    "label": "#FFFFFF",
    "label_2": "#9E9EA6",       # 6.40:1 on #1C1C1E
    "label_3": "#AEAEB6",
    "separator": "#38383A",
    "separator_soft": "#2C2C2E",
    "fill_2": "#2C2C2E",
    "fill_hover": "#3A3A3C",
    "fill_press": "#48484A",
    "seg_track": "#2C2C2E",
    "seg_sel": "#48484A",
    "seg_border": "#58585C",
    "accent": "#0A84FF",
    "accent_fill": "#0974DF",   # white text: 4.59:1
    "accent_hover": "#0863BF",
    "accent_press": "#06519E",
    "accent_text": "#59AFFF",   # #1C1C1E: 7.29:1, #2C2C2E: 5.97:1
    "accent_tint": "#122B46",
    "accent_tint_border": "#1F4B7A",
    "m1_text": "#FFB340",       # #2C2C2E: 7.81:1
    "m1_accent": "#FF9F0A",
    "green_fill": "#1E7E34",    # white text: 5.14:1
    "green_hover": "#18662A",
    "green_press": "#135222",
    "green_text": "#6CE08A",
    "green_tint": "#11301B",
    "green_border": "#1F5731",
    "red_fill": "#C92A2A",      # white text: 5.46:1
    "red_hover": "#AD2222",
    "red_press": "#8F1C1C",
    "red_text": "#FF8A80",
    "red_tint": "#3B1515",
    "red_border": "#6B2424",
    "amber_text": "#FFC46B",
    "amber_tint": "#38270D",
    "amber_border": "#664616",
    "grid_y": "#2C2C2E",
    "grid_x": "#222224",
    "spine_left": "#38383A",
    "spine_bot": "#48484A",
    "scroll_thumb": "#58585C",
    "emblem_bg": "#2C2C2E",
    "emblem_border": "#48484A",
    "emblem_stroke": "#59AFFF",
    "emblem_stroke2": "#FFB340",
    "shadow_alpha": "40",
    "is_dark": "1",
}


def detect_os_dark_mode() -> bool:
    """Respect OS appearance automatically (dark-mode.md: no app-specific toggle)."""
    if sys.platform != "win32":
        return False
    try:
        import winreg

        with winreg.OpenKey(
            winreg.HKEY_CURRENT_USER,
            r"Software\Microsoft\Windows\CurrentVersion\Themes\Personalize",
        ) as key:
            val, _ = winreg.QueryValueEx(key, "AppsUseLightTheme")
            return val == 0
    except OSError:
        return False


def _render_ui_icons(t: Dict[str, str]) -> Dict[str, str]:
    icon_dir = Path(tempfile.gettempdir()) / "foc_ll_studio_icons_v2"
    icon_dir.mkdir(parents=True, exist_ok=True)
    suffix = "d" if t["is_dark"] == "1" else "l"

    def _poly(name: str, w: int, h: int, color: str, stroke: float, pts: list[tuple[float, float]]) -> str:
        p = icon_dir / f"{name}_{suffix}.png"
        pm = QPixmap(w, h)
        pm.fill(Qt.transparent)
        painter = QPainter(pm)
        painter.setRenderHint(QPainter.Antialiasing, True)
        pen = QPen(QColor(color), stroke, Qt.SolidLine, Qt.RoundCap, Qt.RoundJoin)
        painter.setPen(pen)
        painter.drawPolyline(QPolygonF([QPointF(x, y) for x, y in pts]))
        painter.end()
        pm.save(str(p), "PNG")
        return p.as_posix()

    return {
        "check": _poly("check", 24, 24, "#FFFFFF", 3.2, [(5.5, 12.5), (10.2, 17.2), (18.5, 7.2)]),
        "chev_down": _poly("chev_down", 20, 20, t["label_2"], 2.2, [(4.5, 7.5), (10.0, 13.0), (15.5, 7.5)]),
        "chev_up_sm": _poly("chev_up_sm", 16, 12, t["label_2"], 1.9, [(3.5, 8.5), (8.0, 3.8), (12.5, 8.5)]),
        "chev_down_sm": _poly("chev_down_sm", 16, 12, t["label_2"], 1.9, [(3.5, 3.5), (8.0, 8.2), (12.5, 3.5)]),
    }


def build_qss(t: Dict[str, str], icons: Dict[str, str]) -> str:
    return f"""
* {{
    font-family: "Microsoft YaHei UI", "Segoe UI", sans-serif;
    font-size: 12.5px;
    color: {t["label"]};
}}
QMainWindow, QWidget#rootBg {{
    background: {t["bg_grouped"]};
}}
/* Native Desktop Menu Bar */
QMenuBar {{
    background: {t["bg_toolbar"]};
    border-bottom: 1px solid {t["separator_soft"]};
    padding: 2px 8px;
    color: {t["label"]};
}}
QMenuBar::item {{
    background: transparent;
    padding: 4px 10px;
    border-radius: 6px;
    font-size: 12px;
}}
QMenuBar::item:selected {{
    background: {t["fill_2"]};
}}
QMenu {{
    background: {t["bg_cell"]};
    border: 1px solid {t["separator"]};
    border-radius: 10px;
    padding: 5px;
}}
QMenu::item {{
    padding: 6px 24px 6px 12px;
    border-radius: 6px;
    font-size: 12px;
}}
QMenu::item:selected {{
    background: {t["accent_fill"]};
    color: #FFFFFF;
}}
QMenu::separator {{
    height: 1px;
    background: {t["separator_soft"]};
    margin: 4px 8px;
}}
/* Functional Layer: Unified Toolbar */
QFrame#toolbar {{
    background: {t["bg_toolbar"]};
    border-bottom: 1px solid {t["separator"]};
}}
QLabel#appTitle {{
    font-family: "Segoe UI", "Microsoft YaHei UI", sans-serif;
    font-size: 15px;
    font-weight: 700;
    color: {t["label"]};
    padding-bottom: 1px;
}}
QLabel#appSub {{
    font-size: 11px;
    color: {t["label_2"]};
}}
/* Segmented Control (macOS style) */
QFrame#segTrack {{
    background: {t["seg_track"]};
    border-radius: 9px;
    border: 1px solid {t["separator_soft"]};
}}
QPushButton#segBtn {{
    background: transparent;
    border: 1px solid transparent;
    border-radius: 7px;
    padding: 0px 14px;
    min-height: 28px;
    color: {t["label_2"]};
    font-size: 12.5px;
    font-weight: 500;
    min-width: 0px;
}}
QPushButton#segBtn:hover {{
    color: {t["label"]};
}}
QPushButton#segBtn:checked {{
    background: {t["seg_sel"]};
    color: {t["label"]};
    font-weight: 600;
    border: 1px solid {t["seg_border"]};
}}
QPushButton#segBtn:focus {{
    border: 1.5px solid {t["accent"]};
}}
/* Content Layer: Opaque Grouped Cards (no glass on content!) */
QFrame#card {{
    background: {t["bg_cell"]};
    border: 1px solid {t["separator"]};
    border-radius: 14px;
}}
QFrame#kpiTile {{
    background: {t["bg_elevated"]};
    border: 1px solid {t["separator_soft"]};
    border-radius: 10px;
}}
QFrame#hairline {{
    background: {t["separator_soft"]};
    max-height: 1px;
    min-height: 1px;
    border: none;
}}
QFrame#statusBar {{
    background: {t["bg_toolbar"]};
    border-top: 1px solid {t["separator"]};
}}
QLabel#cardTitle {{
    font-size: 14.5px;
    font-weight: 700;
    color: {t["label"]};
}}
QLabel#cardMeta {{
    font-size: 11px;
    color: {t["label_2"]};
}}
QLabel#kpiLabel {{
    font-size: 11px;
    color: {t["label_2"]};
    font-weight: 500;
}}
QLabel#kpiUnit {{
    font-size: 11px;
    color: {t["label_2"]};
}}
QLabel#kpiValue {{
    font-family: "Segoe UI", "Microsoft YaHei UI", sans-serif;
    font-size: 25px;
    font-weight: 700;
    color: {t["label"]};
}}
QLabel#kpiValueM0 {{
    font-family: "Segoe UI", "Microsoft YaHei UI", sans-serif;
    font-size: 25px;
    font-weight: 700;
    color: {t["accent_text"]};
}}
QLabel#kpiValueM1 {{
    font-family: "Segoe UI", "Microsoft YaHei UI", sans-serif;
    font-size: 25px;
    font-weight: 700;
    color: {t["m1_text"]};
}}
QLabel#specKey {{
    font-size: 11.5px;
    color: {t["label_2"]};
}}
QLabel#specVal {{
    font-size: 11.5px;
    color: {t["label"]};
    font-weight: 600;
}}
/* Semantic Status Pills */
QLabel#badgeOk {{
    background: {t["green_tint"]};
    color: {t["green_text"]};
    border: 1px solid {t["green_border"]};
    border-radius: 11px;
    padding: 2px 10px;
    font-size: 11px;
    font-weight: 600;
}}
QLabel#badgeIdle {{
    background: {t["fill_2"]};
    color: {t["label_2"]};
    border: 1px solid {t["separator"]};
    border-radius: 11px;
    padding: 2px 10px;
    font-size: 11px;
    font-weight: 600;
}}
QLabel#badgeWarn {{
    background: {t["amber_tint"]};
    color: {t["amber_text"]};
    border: 1px solid {t["amber_border"]};
    border-radius: 11px;
    padding: 2px 10px;
    font-size: 11px;
    font-weight: 600;
}}
QLabel#badgeErr {{
    background: {t["red_tint"]};
    color: {t["red_text"]};
    border: 1px solid {t["red_border"]};
    border-radius: 11px;
    padding: 2px 10px;
    font-size: 11px;
    font-weight: 600;
}}
/* Buttons — restrained color budget (<= 2 prominent fills per view) */
QPushButton {{
    background: {t["fill_2"]};
    border: 1px solid {t["separator"]};
    border-radius: 8px;
    padding: 0px 12px;
    min-height: 29px;
    color: {t["label"]};
    font-size: 12.5px;
    font-weight: 500;
    min-width: 0px;
}}
QPushButton:hover {{
    background: {t["fill_hover"]};
}}
QPushButton:pressed {{
    background: {t["fill_press"]};
}}
QPushButton:focus {{
    border: 1.5px solid {t["accent"]};
}}
QPushButton:disabled {{
    color: {t["label_2"]};
    background: {t["bg_elevated"]};
}}
QPushButton#btnPrimary {{
    background: {t["accent_fill"]};
    border: 1px solid {t["accent_fill"]};
    color: #FFFFFF;
    font-weight: 600;
}}
QPushButton#btnPrimary:hover {{ background: {t["accent_hover"]}; }}
QPushButton#btnPrimary:pressed {{ background: {t["accent_press"]}; }}

QPushButton#btnTinted {{
    background: {t["accent_tint"]};
    border: 1px solid {t["accent_tint_border"]};
    color: {t["accent_text"]};
    font-weight: 600;
}}
QPushButton#btnTinted:hover {{ border-color: {t["accent_text"]}; }}

QPushButton#btnSuccess {{
    background: {t["green_fill"]};
    border: 1px solid {t["green_fill"]};
    color: #FFFFFF;
    font-weight: 600;
}}
QPushButton#btnSuccess:hover {{ background: {t["green_hover"]}; }}
QPushButton#btnSuccess:pressed {{ background: {t["green_press"]}; }}

QPushButton#btnDangerSoft {{
    background: {t["red_tint"]};
    border: 1px solid {t["red_border"]};
    color: {t["red_text"]};
    font-weight: 600;
}}
QPushButton#btnDangerSoft:hover {{ border-color: {t["red_text"]}; }}

QPushButton#btnDangerSolid {{
    background: {t["red_fill"]};
    border: 1px solid {t["red_fill"]};
    color: #FFFFFF;
    font-weight: 600;
}}
QPushButton#btnDangerSolid:hover {{ background: {t["red_hover"]}; }}
QPushButton#btnDangerSolid:pressed {{ background: {t["red_press"]}; }}

QPushButton#btnWarnSoft {{
    background: {t["amber_tint"]};
    border: 1px solid {t["amber_border"]};
    color: {t["amber_text"]};
    font-weight: 600;
}}
QPushButton#btnWarnSoft:hover {{ border-color: {t["amber_text"]}; }}

QPushButton#chipBtn {{
    background: {t["fill_2"]};
    border: 1px solid {t["separator_soft"]};
    border-radius: 7px;
    padding: 0px 6px;
    min-height: 26px;
    font-size: 11.5px;
    color: {t["label"]};
    font-weight: 500;
    min-width: 0px;
}}
QPushButton#chipBtn:hover {{
    background: {t["accent_tint"]};
    border-color: {t["accent_tint_border"]};
    color: {t["accent_text"]};
}}
QPushButton#chipBtn:pressed {{
    background: {t["accent_fill"]};
    color: #FFFFFF;
}}
QPushButton#ghostBtn {{
    background: transparent;
    border: 1px solid {t["separator"]};
    border-radius: 8px;
    padding: 0px 10px;
    min-height: 28px;
    color: {t["label_2"]};
    font-size: 12px;
    font-weight: 500;
}}
QPushButton#ghostBtn:hover {{
    background: {t["fill_2"]};
    color: {t["label"]};
}}
/* Inputs */
QLineEdit, QDoubleSpinBox, QSpinBox, QComboBox {{
    background: {t["bg_field"]};
    border: 1px solid {t["separator"]};
    border-radius: 8px;
    padding: 3px 8px;
    min-height: 24px;
    color: {t["label"]};
    font-size: 12.5px;
    selection-background-color: {t["accent_fill"]};
    selection-color: #FFFFFF;
}}
QDoubleSpinBox, QSpinBox {{
    padding-right: 22px;
}}
QComboBox {{
    padding-right: 24px;
}}
QLineEdit:focus, QDoubleSpinBox:focus, QSpinBox:focus, QComboBox:focus {{
    background: {t["bg_cell"]};
    border: 1.5px solid {t["accent"]};
}}
QComboBox::drop-down {{
    subcontrol-origin: padding;
    subcontrol-position: top right;
    width: 22px;
    border: none;
    background: transparent;
}}
QComboBox::down-arrow {{
    image: url("{icons["chev_down"]}");
    width: 10px;
    height: 10px;
}}
QDoubleSpinBox::up-button, QSpinBox::up-button {{
    subcontrol-origin: border;
    subcontrol-position: top right;
    width: 20px;
    border: none;
    border-left: 1px solid {t["separator"]};
    border-top-right-radius: 8px;
    background: transparent;
}}
QDoubleSpinBox::down-button, QSpinBox::down-button {{
    subcontrol-origin: border;
    subcontrol-position: bottom right;
    width: 20px;
    border: none;
    border-left: 1px solid {t["separator"]};
    border-top: 1px solid {t["separator"]};
    border-bottom-right-radius: 8px;
    background: transparent;
}}
QDoubleSpinBox::up-button:hover, QSpinBox::up-button:hover,
QDoubleSpinBox::down-button:hover, QSpinBox::down-button:hover {{
    background: {t["fill_hover"]};
}}
QDoubleSpinBox::up-arrow, QSpinBox::up-arrow {{
    image: url("{icons["chev_up_sm"]}");
    width: 8px;
    height: 6px;
}}
QDoubleSpinBox::down-arrow, QSpinBox::down-arrow {{
    image: url("{icons["chev_down_sm"]}");
    width: 8px;
    height: 6px;
}}
QComboBox QAbstractItemView {{
    background: {t["bg_cell"]};
    border: 1px solid {t["separator"]};
    border-radius: 8px;
    selection-background-color: {t["accent_fill"]};
    selection-color: #FFFFFF;
    outline: 0;
    padding: 3px;
}}
QPlainTextEdit {{
    background: {t["bg_log"]};
    border: none;
    border-radius: 8px;
    padding: 8px;
    color: {t["label"]};
}}
/* Slider */
QSlider::groove:horizontal {{
    height: 4px;
    background: {t["separator"]};
    border-radius: 2px;
}}
QSlider::sub-page:horizontal {{
    background: {t["accent"]};
    border-radius: 2px;
}}
QSlider::handle:horizontal {{
    background: #FFFFFF;
    border: 1px solid #C7C7CC;
    width: 16px;
    height: 16px;
    margin: -7px 0;
    border-radius: 9px;
}}
QSlider::handle:horizontal:hover {{
    border: 1.5px solid {t["accent"]};
}}
/* Checkboxes */
QCheckBox {{
    spacing: 6px;
    color: {t["label"]};
    font-size: 12px;
}}
QCheckBox::indicator {{
    width: 16px;
    height: 16px;
    border-radius: 4px;
    border: 1px solid {t["separator"]};
    background: {t["bg_cell"]};
}}
QCheckBox::indicator:hover {{
    border-color: {t["accent"]};
}}
QCheckBox::indicator:checked {{
    background: {t["accent_fill"]};
    border-color: {t["accent_fill"]};
    image: url("{icons["check"]}");
}}
/* Scrollbars */
QScrollBar:vertical {{
    background: transparent;
    width: 8px;
    margin: 2px;
}}
QScrollBar::handle:vertical {{
    background: {t["scroll_thumb"]};
    border-radius: 4px;
    min-height: 24px;
}}
QScrollBar::add-line:vertical, QScrollBar::sub-line:vertical {{
    height: 0px;
}}
"""


def fmt_num(val: float, digits: int = 2) -> str:
    if not math.isfinite(val):
        return "--"
    return f"{val:.{digits}f}"


def add_soft_shadow(widget: QWidget, tokens: Dict[str, str], blur: int = 16, y_off: int = 2) -> None:
    eff = QGraphicsDropShadowEffect(widget)
    eff.setBlurRadius(blur)
    eff.setOffset(0, y_off)
    eff.setColor(QColor(0, 0, 0, int(tokens["shadow_alpha"])))
    widget.setGraphicsEffect(eff)


def make_hairline() -> QFrame:
    line = QFrame()
    line.setObjectName("hairline")
    line.setFrameShape(QFrame.HLine)
    return line


def set_badge(lbl: QLabel, text: str, style_id: str) -> None:
    if lbl.text() != text:
        lbl.setText(text)
    if lbl.objectName() != style_id:
        lbl.setObjectName(style_id)
        lbl.style().unpolish(lbl)
        lbl.style().polish(lbl)


def style_mpl_ax(ax, t: Dict[str, str], ylabel: str = "", xlabel: str = "") -> None:
    ax.set_facecolor(t["bg_cell"])
    ax.tick_params(colors=t["label_2"], labelsize=8, length=0, pad=5)
    ax.grid(True, axis="y", color=t["grid_y"], linestyle="-", linewidth=0.8)
    ax.grid(True, axis="x", color=t["grid_x"], linestyle=":", linewidth=0.6)
    ax.spines["top"].set_visible(False)
    ax.spines["right"].set_visible(False)
    ax.spines["left"].set_color(t["spine_left"])
    ax.spines["bottom"].set_color(t["spine_bot"])
    if ylabel:
        ax.set_ylabel(ylabel, color=t["label_2"], fontsize=8.5, fontweight="medium")
    if xlabel:
        ax.set_xlabel(xlabel, color=t["label_2"], fontsize=8)


class FocEmblemWidget(QWidget):
    """Bespoke vector mark: subtle dual-phase FOC sine waves inside a rounded square."""

    def __init__(self, tokens: Dict[str, str], parent: QWidget | None = None) -> None:
        super().__init__(parent)
        self._t = tokens
        self.setFixedSize(32, 32)
        self.setToolTip("FOC_LL Studio — 双轴磁场定向控制")

    def paintEvent(self, _event) -> None:
        p = QPainter(self)
        p.setRenderHint(QPainter.Antialiasing, True)
        rect = QRectF(0.75, 0.75, self.width() - 1.5, self.height() - 1.5)
        p.setPen(QPen(QColor(self._t["emblem_border"]), 1.0))
        p.setBrush(QColor(self._t["emblem_bg"]))
        p.drawRoundedRect(rect, 8.0, 8.0)

        # Dual-axis 120-degree phase waves (product-specific signature)
        cx_pad = 6.0
        span = self.width() - 2 * cx_pad
        mid = self.height() / 2.0
        amp = 6.5

        pts_a = [
            QPointF(cx_pad + span * (i / 28.0), mid - amp * math.sin(2.0 * math.pi * i / 28.0))
            for i in range(29)
        ]
        pts_b = [
            QPointF(cx_pad + span * (i / 28.0), mid - amp * math.sin(2.0 * math.pi * i / 28.0 - 2.094))
            for i in range(29)
        ]
        p.setPen(QPen(QColor(self._t["emblem_stroke2"]), 1.8, Qt.SolidLine, Qt.RoundCap, Qt.RoundJoin))
        p.drawPolyline(QPolygonF(pts_b))
        p.setPen(QPen(QColor(self._t["emblem_stroke"]), 2.1, Qt.SolidLine, Qt.RoundCap, Qt.RoundJoin))
        p.drawPolyline(QPolygonF(pts_a))
        p.end()


class HistoryLineEdit(QLineEdit):
    """Console command box with Up/Down history recall."""

    def __init__(self, history_ref: List[str], parent: QWidget | None = None) -> None:
        super().__init__(parent)
        self._hist = history_ref
        self._idx = 0

    def record(self, cmd: str) -> None:
        self._hist.append(cmd)
        self._idx = len(self._hist)

    def keyPressEvent(self, event) -> None:
        if event.key() == Qt.Key_Up and self._hist:
            self._idx = max(0, self._idx - 1)
            self.setText(self._hist[self._idx])
            return
        if event.key() == Qt.Key_Down and self._hist:
            self._idx = min(len(self._hist), self._idx + 1)
            self.setText(self._hist[self._idx] if self._idx < len(self._hist) else "")
            return
        super().keyPressEvent(event)


class AxisCard(QFrame):
    """Precision dual-axis FOC control card (opaque content layer)."""

    def __init__(self, axis: int, link: FocLink, tokens: Dict[str, str], parent: QWidget | None = None) -> None:
        super().__init__(parent)
        self.setObjectName("card")
        self.setSizePolicy(QSizePolicy.Expanding, QSizePolicy.Preferred)
        self.setMinimumWidth(0)
        add_soft_shadow(self, tokens, blur=16, y_off=2)
        self.axis = axis
        self.link = link
        self._t = tokens
        self._dot_color = tokens["accent"] if axis == 0 else tokens["m1_accent"]
        self._build_ui()

    def _build_kpi(self, title: str, unit: str, value_obj: str = "kpiValue") -> tuple[QFrame, QLabel]:
        tile = QFrame()
        tile.setObjectName("kpiTile")
        lv = QVBoxLayout(tile)
        lv.setContentsMargins(12, 8, 12, 8)
        lv.setSpacing(2)
        top = QHBoxLayout()
        top.setSpacing(4)
        lt = QLabel(title)
        lt.setObjectName("kpiLabel")
        lu = QLabel(unit)
        lu.setObjectName("kpiUnit")
        top.addWidget(lt)
        top.addStretch()
        top.addWidget(lu)
        val = QLabel("--")
        val.setObjectName(value_obj)
        lv.addLayout(top)
        lv.addWidget(val)
        return tile, val

    def _build_ui(self) -> None:
        root = QVBoxLayout(self)
        root.setContentsMargins(14, 12, 14, 12)
        root.setSpacing(9)

        # Header
        hdr = QHBoxLayout()
        hdr.setSpacing(8)
        dot = QLabel()
        dot.setFixedSize(10, 10)
        dot.setStyleSheet(f"background:{self._dot_color}; border-radius:5px;")
        title = QLabel(f"M{self.axis} 电机")
        title.setObjectName("cardTitle")
        meta = QLabel(f"TIM{'1' if self.axis == 0 else '8'} · DRV8313 · {'I2C1' if self.axis == 0 else 'I2C3'}")
        meta.setObjectName("cardMeta")

        self.lbl_state = QLabel("未连接")
        self.lbl_state.setObjectName("badgeIdle")
        self.lbl_cal = QLabel("标定 --")
        self.lbl_cal.setObjectName("badgeIdle")

        hdr.addWidget(dot)
        hdr.addWidget(title)
        hdr.addWidget(meta)
        hdr.addStretch()
        hdr.addWidget(self.lbl_cal)
        hdr.addWidget(self.lbl_state)
        root.addLayout(hdr)

        # Hero KPI tiles (identical typography scale across both axes)
        kpi_row = QHBoxLayout()
        kpi_row.setSpacing(8)
        t_rpm, self.lbl_rpm = self._build_kpi("转速", "RPM", value_obj=("kpiValueM0" if self.axis == 0 else "kpiValueM1"))
        t_iq, self.lbl_iq = self._build_kpi("力矩电流 Iq", "A")
        t_vb, self.lbl_vbus = self._build_kpi("母线电压", "V")
        kpi_row.addWidget(t_rpm, 1)
        kpi_row.addWidget(t_iq, 1)
        kpi_row.addWidget(t_vb, 1)
        root.addLayout(kpi_row)

        # Spec readout strip
        spec = QGridLayout()
        spec.setHorizontalSpacing(14)
        spec.setVerticalSpacing(3)
        spec.setContentsMargins(2, 0, 2, 0)

        self.lbl_pos = self._mk_val()
        self.lbl_id = self._mk_val()
        self.lbl_jpos = self._mk_val()
        self.lbl_mode = self._mk_val()
        self.lbl_temp = self._mk_val()
        self.lbl_temp.setSizePolicy(QSizePolicy.Ignored, QSizePolicy.Preferred)
        self.lbl_fault = QLabel("正常")
        self.lbl_fault.setStyleSheet(f"color:{self._t['green_text']}; font-size:11.5px; font-weight:600;")

        pairs = [
            (0, 0, "机械角", self.lbl_pos),
            (0, 2, "Id 电流", self.lbl_id),
            (0, 4, "模式", self.lbl_mode),
            (1, 0, "关节角", self.lbl_jpos),
            (1, 2, "编码器", self.lbl_temp),
            (1, 4, "状态", self.lbl_fault),
        ]
        for r, c, ktxt, vlbl in pairs:
            kl = QLabel(ktxt)
            kl.setObjectName("specKey")
            spec.addWidget(kl, r, c)
            spec.addWidget(vlbl, r, c + 1)
        spec.setColumnStretch(1, 1)
        spec.setColumnStretch(3, 1)
        spec.setColumnStretch(5, 1)
        root.addLayout(spec)

        root.addWidget(make_hairline())

        # Primary actions (single solid fill per axis + soft secondary controls)
        btn_row = QHBoxLayout()
        btn_row.setSpacing(8)
        b_en = QPushButton("使能运行")
        b_en.setObjectName("btnSuccess")
        b_en.setAccessibleName(f"使能运行 M{self.axis}")
        b_en.clicked.connect(lambda: self.link.send_cmd(f"enable {self.axis} 1"))
        b_dis = QPushButton("停机")
        b_dis.setObjectName("btnDangerSoft")
        b_dis.setAccessibleName(f"停机 M{self.axis}")
        b_dis.clicked.connect(lambda: self.link.send_cmd(f"enable {self.axis} 0"))
        b_zero = QPushButton("设为零点")
        b_zero.setAccessibleName(f"将 M{self.axis} 当前位置设为零点")
        b_zero.clicked.connect(lambda: self.link.send_cmd(f"zero {self.axis}"))
        btn_row.addWidget(b_en, 2)
        btn_row.addWidget(b_dis, 2)
        btn_row.addWidget(b_zero, 1)
        root.addLayout(btn_row)

        # Target setpoint control (tinted button preserves restrained color budget)
        ctrl_box = QHBoxLayout()
        ctrl_box.setSpacing(7)
        self.cmb_mode = QComboBox()
        self.cmb_mode.addItems(["速度 (RPM)", "力矩 Iq (A)", "位置 (rad)", "直轴 Id (A)"])
        self.cmb_mode.currentIndexChanged.connect(self._on_mode_changed)

        self.spin_target = QDoubleSpinBox()
        self.spin_target.setDecimals(3)
        self.spin_target.setRange(-2500.0, 2500.0)
        self.spin_target.setSingleStep(50.0)
        self.spin_target.setValue(0.0)

        self.btn_send = QPushButton("下发目标")
        self.btn_send.setObjectName("btnTinted")
        self.btn_send.clicked.connect(self.send_target)

        ctrl_box.addWidget(self.cmb_mode)
        ctrl_box.addWidget(self.spin_target, 1)
        ctrl_box.addWidget(self.btn_send)
        root.addLayout(ctrl_box)

        self.slider = QSlider(Qt.Horizontal)
        self.slider.setRange(-1800, 1800)
        self.slider.setAccessibleName(f"M{self.axis} 目标值滑块")
        self.slider.valueChanged.connect(self._on_slider)
        root.addWidget(self.slider)

        # Quick chips + calibration actions
        bottom_row = QHBoxLayout()
        bottom_row.setSpacing(5)
        for label, val in [("-600", -600), ("-300", -300), ("0", 0), ("+300", 300), ("+600", 600), ("+1200", 1200)]:
            bq = QPushButton(label)
            bq.setObjectName("chipBtn")
            bq.clicked.connect(lambda _=False, v=val: self._apply_quick(v))
            bottom_row.addWidget(bq, 1)

        b_cal = QPushButton("标定")
        b_cal.setObjectName("btnWarnSoft")
        b_cal.setToolTip("完整标定（电角度零位 + 齿槽补偿表）")
        b_cal.setStyleSheet("padding: 0px 9px; min-height: 26px; font-size: 11.5px;")
        b_cal.clicked.connect(self._confirm_calibrate)
        b_cog = QPushButton("齿槽")
        b_cog.setObjectName("ghostBtn")
        b_cog.setToolTip("仅重新标定齿槽转矩补偿表")
        b_cog.setStyleSheet("padding: 0px 9px; min-height: 26px; font-size: 11.5px;")
        b_cog.clicked.connect(lambda: self.link.send_cmd(f"cogging calibrate {self.axis}"))
        bottom_row.addSpacing(4)
        bottom_row.addWidget(b_cal)
        bottom_row.addWidget(b_cog)
        root.addLayout(bottom_row)

    @staticmethod
    def _mk_val() -> QLabel:
        l = QLabel("--")
        l.setObjectName("specVal")
        return l

    def _on_mode_changed(self, idx: int) -> None:
        self.slider.blockSignals(True)
        if idx == 0:
            self.spin_target.setRange(-2500.0, 2500.0)
            self.spin_target.setSingleStep(50.0)
            self.slider.setRange(-1800, 1800)
        elif idx in (1, 3):
            self.spin_target.setRange(-0.85, 0.85)
            self.spin_target.setSingleStep(0.05)
            self.slider.setRange(-85, 85)
        else:
            self.spin_target.setRange(-100.0, 100.0)
            self.spin_target.setSingleStep(0.5)
            self.slider.setRange(-314, 314)
        self.spin_target.setValue(0.0)
        self.slider.setValue(0)
        self.slider.blockSignals(False)

    def _on_slider(self, raw: int) -> None:
        idx = self.cmb_mode.currentIndex()
        val = float(raw) if idx == 0 else raw / 100.0
        self.spin_target.blockSignals(True)
        self.spin_target.setValue(val)
        self.spin_target.blockSignals(False)

    def _apply_quick(self, val: int) -> None:
        self.cmb_mode.setCurrentIndex(0)
        self.spin_target.setValue(float(val))
        self.slider.blockSignals(True)
        self.slider.setValue(max(-1800, min(1800, val)))
        self.slider.blockSignals(False)
        self.send_target()

    def send_target(self) -> None:
        idx = self.cmb_mode.currentIndex()
        val = self.spin_target.value()
        cmd = {
            0: f"speed {self.axis} {val:.3f}",
            1: f"iq {self.axis} {val:.4f}",
            2: f"position {self.axis} {val:.4f}",
            3: f"id {self.axis} {val:.4f}",
        }[idx]
        self.link.send_cmd(cmd)

    def _confirm_calibrate(self) -> None:
        ret = QMessageBox.question(
            self,
            f"M{self.axis} 完整标定确认",
            f"即将对 M{self.axis} 执行电角度零位与齿槽标定：\n"
            "• 请确保电机空载且可以自由旋转；\n"
            "• 标定期间另一轴将保持关闭；\n"
            "• 预计耗时约 20～40 秒，结果写入内部 Flash。\n\n确认开始？",
            QMessageBox.Yes | QMessageBox.No,
            QMessageBox.No,
        )
        if ret == QMessageBox.Yes:
            self.link.send_cmd(f"calibrate {self.axis}")

    def update_telemetry(self, t: AxisTelemetry) -> None:
        self.lbl_rpm.setText(fmt_num(t.rpm, 1))
        self.lbl_iq.setText(fmt_num(t.iq_a, 3))
        self.lbl_vbus.setText(fmt_num(t.vbus, 2))
        self.lbl_pos.setText(f"{fmt_num(t.mech_deg, 1)}°" if math.isfinite(t.mech_deg) else "--")
        self.lbl_id.setText(f"{fmt_num(t.id_a, 3)} A" if math.isfinite(t.id_a) else "--")
        self.lbl_jpos.setText(f"{fmt_num(t.joint_pos, 2)} rad" if t.pos_valid and math.isfinite(t.joint_pos) else "--")
        self.lbl_mode.setText(MODE_NAMES.get(t.control_mode, str(t.control_mode)))
        self.lbl_fault.setText(decode_faults(t.faults))

        if t.faults:
            set_badge(self.lbl_state, "● 故障", "badgeErr")
            self.lbl_fault.setStyleSheet(f"color:{self._t['red_text']}; font-size:11.5px; font-weight:600;")
        elif t.running:
            set_badge(self.lbl_state, "● 运行中", "badgeOk")
            self.lbl_fault.setStyleSheet(f"color:{self._t['green_text']}; font-size:11.5px; font-weight:600;")
        else:
            set_badge(self.lbl_state, "待机", "badgeIdle")
            self.lbl_fault.setStyleSheet(f"color:{self._t['green_text']}; font-size:11.5px; font-weight:600;")

        set_badge(self.lbl_cal, "已标定" if t.calibrated else "未标定", "badgeOk" if t.calibrated else "badgeWarn")

    def update_enc_diag(self, enc_st: str, mag: str, nflt: str) -> None:
        if nflt == "1":
            self.lbl_temp.setText("nFLT 告警")
            self.lbl_temp.setStyleSheet(f"color:{self._t['red_text']}; font-size:11.5px; font-weight:600;")
            return
        if enc_st not in ("0", "4"):
            self.lbl_temp.setText(f"离线 ({enc_st})")
            self.lbl_temp.setStyleSheet(f"color:{self._t['red_text']}; font-size:11.5px; font-weight:600;")
        elif mag == "0":
            self.lbl_temp.setText("正常")
            self.lbl_temp.setStyleSheet(f"color:{self._t['green_text']}; font-size:11.5px; font-weight:600;")
        elif mag == "2":
            self.lbl_temp.setText("弱磁 (ML)")
            self.lbl_temp.setStyleSheet(f"color:{self._t['amber_text']}; font-size:11.5px; font-weight:600;")
        else:
            self.lbl_temp.setText(f"告警 (0x{mag})")
            self.lbl_temp.setStyleSheet(f"color:{self._t['amber_text']}; font-size:11.5px; font-weight:600;")


class MainWindow(QMainWindow):
    def __init__(self, tokens: Dict[str, str]) -> None:
        super().__init__()
        self._t = tokens
        self.setWindowTitle("FOC_LL Studio — STM32G474 双轴无刷控制")
        self.resize(1380, 880)

        self.link = FocLink()
        self.paused = False
        self.start_time = time.time()

        self.hist_len = 750
        self.hist: List[Dict[str, deque]] = [
            {
                "t": deque(maxlen=self.hist_len),
                "rpm": deque(maxlen=self.hist_len),
                "target": deque(maxlen=self.hist_len),
                "iq": deque(maxlen=self.hist_len),
                "id": deque(maxlen=self.hist_len),
                "vbus": deque(maxlen=self.hist_len),
            }
            for _ in range(2)
        ]

        self.vofa_len = 1500
        self.vofa_t: deque = deque(maxlen=self.vofa_len)
        self.vofa_ch: List[deque] = [deque(maxlen=self.vofa_len) for _ in range(14)]
        self.vofa_count = 0
        self.cmd_history: List[str] = []

        self._build_ui()
        self._build_menu_bar()

        self.timer = QTimer(self)
        self.timer.timeout.connect(self._on_tick)
        self.timer.start(40)

        self.thermal_timer = QTimer(self)
        self.thermal_timer.timeout.connect(self._poll_diag)
        self.thermal_timer.start(1500)

    def _build_menu_bar(self) -> None:
        """macOS HIG (the-menu-bar.md): every toolbar command reachable from menu bar + standard shortcuts."""
        mb = self.menuBar()

        m_dev = mb.addMenu("设备(&D)")
        act_scan = QAction("刷新设备列表", self)
        act_scan.setShortcut(QKeySequence("Ctrl+R"))
        act_scan.triggered.connect(self._refresh_devices)
        act_conn = QAction("连接 / 断开", self)
        act_conn.setShortcut(QKeySequence("Ctrl+O"))
        act_conn.triggered.connect(self._toggle_connect)
        act_demo = QAction("进入离线演示模式", self)
        act_demo.triggered.connect(self._start_demo)
        act_exp = QAction("导出当前 CSV…", self)
        act_exp.setShortcut(QKeySequence("Ctrl+S"))
        act_exp.triggered.connect(self._export_active_csv)
        act_quit = QAction("退出", self)
        act_quit.setShortcut(QKeySequence("Ctrl+Q"))
        act_quit.triggered.connect(self.close)
        for a in (act_scan, act_conn, act_demo):
            m_dev.addAction(a)
        m_dev.addSeparator()
        m_dev.addAction(act_exp)
        m_dev.addSeparator()
        m_dev.addAction(act_quit)

        m_ctrl = mb.addMenu("控制(&C)")
        act_en_all = QAction("双轴使能运行", self)
        act_en_all.triggered.connect(lambda: (self.link.send_cmd("enable 0 1"), self.link.send_cmd("enable 1 1")))
        act_estop = QAction("双轴急停", self)
        act_estop.setShortcut(QKeySequence("Ctrl+Shift+E"))
        act_estop.triggered.connect(self._estop_all)
        act_pause = QAction("暂停 / 继续波形", self)
        act_pause.setShortcut(QKeySequence("Ctrl+P"))
        act_pause.triggered.connect(self._toggle_pause)
        act_clr = QAction("清空当前波形 / 日志", self)
        act_clr.setShortcut(QKeySequence("Ctrl+L"))
        act_clr.triggered.connect(self._clear_active_view)
        m_ctrl.addAction(act_en_all)
        m_ctrl.addAction(act_estop)
        m_ctrl.addSeparator()
        m_ctrl.addAction(act_pause)
        m_ctrl.addAction(act_clr)

        m_view = mb.addMenu("视图(&V)")
        vg = QActionGroup(self)
        for i, name in enumerate(["双轴监控", "参数调优", "高速示波器", "终端日志"]):
            act = QAction(name, self, checkable=True)
            act.setShortcut(QKeySequence(f"Ctrl+{i + 1}"))
            act.triggered.connect(lambda _=False, idx=i: self._switch_page_synced(idx))
            if i == 0:
                act.setChecked(True)
            vg.addAction(act)
            m_view.addAction(act)
        self._view_actions = vg.actions()

        m_diag = mb.addMenu("诊断(&G)")
        for label, cmd in [
            ("硬件信息 (info)", "info"),
            ("M0 诊断 (diag 0)", "diag 0"),
            ("M1 诊断 (diag 1)", "diag 1"),
            ("读取 M0 参数", "param show 0"),
            ("读取 M1 参数", "param show 1"),
            ("读取 CAN 配置", "can show"),
        ]:
            a = QAction(label, self)
            a.triggered.connect(lambda _=False, c=cmd: self.link.send_cmd(c))
            m_diag.addAction(a)

    def _export_active_csv(self) -> None:
        if self.pages.currentIndex() == 2:
            self._export_vofa_csv()
        else:
            self._export_host_csv()

    def _clear_active_view(self) -> None:
        idx = self.pages.currentIndex()
        if idx == 2:
            self._clear_vofa()
        elif idx == 3:
            self.txt_log.clear()
        else:
            self._clear_plots()

    def _switch_page_synced(self, idx: int) -> None:
        self.pages.setCurrentIndex(idx)
        btn = self.seg_group.button(idx)
        if btn and not btn.isChecked():
            btn.setChecked(True)
        if hasattr(self, "_view_actions") and idx < len(self._view_actions):
            self._view_actions[idx].setChecked(True)

    def _build_ui(self) -> None:
        central = QWidget()
        central.setObjectName("rootBg")
        self.setCentralWidget(central)
        outer = QVBoxLayout(central)
        outer.setContentsMargins(0, 0, 0, 0)
        outer.setSpacing(0)

        # ---- Functional Layer: Unified Toolbar ----
        toolbar = QFrame()
        toolbar.setObjectName("toolbar")
        toolbar.setFixedHeight(60)
        tb = QHBoxLayout(toolbar)
        tb.setContentsMargins(16, 8, 16, 8)
        tb.setSpacing(10)

        emblem = FocEmblemWidget(self._t)
        title_col = QVBoxLayout()
        title_col.setSpacing(0)
        t_main = QLabel("FOC_LL Studio")
        t_main.setObjectName("appTitle")
        t_sub = QLabel("C2208 · 0.03 Ω · DRV8313")
        t_sub.setObjectName("appSub")
        title_col.addWidget(t_main)
        title_col.addWidget(t_sub)

        self.lbl_conn = QLabel("● 未连接")
        self.lbl_conn.setObjectName("badgeIdle")
        self.lbl_conn.setFixedHeight(26)
        self.lbl_conn.setAlignment(Qt.AlignCenter)

        tb.addWidget(emblem, 0, Qt.AlignVCenter)
        tb.addLayout(title_col)
        tb.addSpacing(4)
        tb.addWidget(self.lbl_conn, 0, Qt.AlignVCenter)
        tb.addStretch()

        # Center Segmented Control
        seg_track = QFrame()
        seg_track.setObjectName("segTrack")
        sl = QHBoxLayout(seg_track)
        sl.setContentsMargins(3, 3, 3, 3)
        sl.setSpacing(2)
        self.seg_group = QButtonGroup(self)
        self.seg_group.setExclusive(True)
        for i, name in enumerate(["双轴监控", "参数调优", "高速示波器", "终端日志"]):
            b = QPushButton(name)
            b.setObjectName("segBtn")
            b.setCheckable(True)
            b.setFocusPolicy(Qt.TabFocus)
            if i == 0:
                b.setChecked(True)
            self.seg_group.addButton(b, i)
            sl.addWidget(b)
        self.seg_group.idClicked.connect(self._switch_page_synced)
        tb.addWidget(seg_track)
        tb.addStretch()

        # Right Toolbar Controls (single prominent fill when disconnected + safety E-stop)
        self.cmb_dev = QComboBox()
        self.cmb_dev.setMinimumWidth(215)
        self.cmb_dev.setMaximumWidth(265)
        self.cmb_dev.setAccessibleName("USB 设备选择")
        b_scan = QPushButton("刷新")
        b_scan.setObjectName("ghostBtn")
        b_scan.clicked.connect(self._refresh_devices)
        self.btn_conn = QPushButton("连接")
        self.btn_conn.setObjectName("btnPrimary")
        self.btn_conn.clicked.connect(self._toggle_connect)
        self.btn_demo = QPushButton("演示")
        self.btn_demo.setObjectName("ghostBtn")
        self.btn_demo.setToolTip("进入 C2208 离线仿真演示模式")
        self.btn_demo.clicked.connect(self._start_demo)
        b_estop = QPushButton("急停")
        b_estop.setObjectName("btnDangerSolid")
        b_estop.setToolTip("立即失能双轴输出 (Ctrl+Shift+E)")
        b_estop.clicked.connect(self._estop_all)

        tb.addWidget(self.cmb_dev)
        tb.addWidget(b_scan)
        tb.addWidget(self.btn_conn)
        tb.addWidget(self.btn_demo)
        tb.addWidget(b_estop)
        outer.addWidget(toolbar)

        # Calibration Progress Banner
        self.lbl_progress = QLabel("")
        self.lbl_progress.setVisible(False)
        self.lbl_progress.setStyleSheet(
            f"background:{self._t['amber_tint']}; color:{self._t['amber_text']}; "
            f"border-bottom:1px solid {self._t['amber_border']}; padding:7px 18px; font-weight:600;"
        )
        outer.addWidget(self.lbl_progress)

        # Page Stack
        self.pages = QStackedWidget()
        self.pages.addWidget(self._build_monitor_tab())
        self.pages.addWidget(self._build_config_tab())
        self.pages.addWidget(self._build_vofa_tab())
        self.pages.addWidget(self._build_console_tab())
        outer.addWidget(self.pages, 1)

        # Non-critical hardware info bar (windows.md: no critical status kept only here)
        sbar = QFrame()
        sbar.setObjectName("statusBar")
        sbar.setFixedHeight(32)
        sb = QHBoxLayout(sbar)
        sb.setContentsMargins(16, 0, 16, 0)
        sb.setSpacing(10)
        self.lbl_info = QLabel("STM32G474RBT6 · 2×DRV8313RHHR · 4×INA181A2 (0.03 Ω, ±1.10 A) · 2×AS5600 · 内部 Flash")
        self.lbl_info.setSizePolicy(QSizePolicy.Ignored, QSizePolicy.Preferred)
        self.lbl_info.setStyleSheet(f"color:{self._t['label_2']}; font-size:11px;")
        sb.addWidget(self.lbl_info, 1)

        lbl_m = QLabel("协议模式")
        lbl_m.setStyleSheet(f"color:{self._t['label_2']}; font-size:11px;")
        self.cmb_usb_mode = QComboBox()
        self.cmb_usb_mode.addItems(["Host 50 Hz", "Config", "VOFA+ 1 kHz"])
        self.cmb_usb_mode.setStyleSheet("padding:1px 22px 1px 8px; font-size:11.5px; min-height:22px;")
        self.cmb_usb_mode.currentIndexChanged.connect(self._on_usb_mode_changed)
        sb.addWidget(lbl_m)
        sb.addWidget(self.cmb_usb_mode)
        outer.addWidget(sbar)

        self._refresh_devices()
        central.setFocusPolicy(Qt.ClickFocus)
        central.setFocus()

    def _build_monitor_tab(self) -> QWidget:
        w = QWidget()
        v = QVBoxLayout(w)
        v.setContentsMargins(16, 14, 16, 12)
        v.setSpacing(12)

        cards = QHBoxLayout()
        cards.setSpacing(14)
        self.card_m0 = AxisCard(0, self.link, self._t)
        self.card_m1 = AxisCard(1, self.link, self._t)
        cards.addWidget(self.card_m0, 1)
        cards.addWidget(self.card_m1, 1)
        v.addLayout(cards)

        chart_card = QFrame()
        chart_card.setObjectName("card")
        add_soft_shadow(chart_card, self._t, blur=16, y_off=2)
        cv = QVBoxLayout(chart_card)
        cv.setContentsMargins(14, 10, 14, 10)
        cv.setSpacing(6)

        pbar = QHBoxLayout()
        pbar.setSpacing(10)
        lbl_ct = QLabel("实时遥测波形")
        lbl_ct.setObjectName("cardTitle")
        self.chk_m0 = QCheckBox("M0")
        self.chk_m0.setChecked(True)
        self.chk_m1 = QCheckBox("M1")
        self.chk_m1.setChecked(True)
        self.cmb_win = QComboBox()
        self.cmb_win.addItems(["2 秒", "5 秒", "15 秒"])
        self.cmb_win.setCurrentIndex(1)
        self.btn_pause = QPushButton("暂停")
        self.btn_pause.setObjectName("ghostBtn")
        self.btn_pause.clicked.connect(self._toggle_pause)
        b_clr = QPushButton("清空")
        b_clr.setObjectName("ghostBtn")
        b_clr.clicked.connect(self._clear_plots)
        b_csv = QPushButton("导出 CSV")
        b_csv.setObjectName("ghostBtn")
        b_csv.clicked.connect(self._export_host_csv)

        pbar.addWidget(lbl_ct)
        pbar.addSpacing(8)
        pbar.addWidget(self.chk_m0)
        pbar.addWidget(self.chk_m1)
        pbar.addSpacing(6)
        wlbl = QLabel("时间窗")
        wlbl.setStyleSheet(f"color:{self._t['label_2']}; font-size:11.5px;")
        pbar.addWidget(wlbl)
        pbar.addWidget(self.cmb_win)
        pbar.addStretch()
        pbar.addWidget(self.btn_pause)
        pbar.addWidget(b_clr)
        pbar.addWidget(b_csv)
        cv.addLayout(pbar)

        bg = self._t["bg_cell"]
        self.mon_fig = Figure(figsize=(10, 4.0), facecolor=bg)
        self.mon_canvas = FigureCanvas(self.mon_fig)
        self.ax_rpm = self.mon_fig.add_subplot(211)
        self.ax_cur = self.mon_fig.add_subplot(212, sharex=self.ax_rpm)
        style_mpl_ax(self.ax_rpm, self._t, ylabel="转速 (RPM)")
        style_mpl_ax(self.ax_cur, self._t, ylabel="电流 (A)", xlabel="时间 (s)")

        leg_col = self._t["label"]
        (self.l_m0_rpm,) = self.ax_rpm.plot([], [], color="#007AFF", lw=1.8, label="M0 RPM")
        (self.l_m0_tgt,) = self.ax_rpm.plot([], [], color="#007AFF", lw=1.1, ls="--", alpha=0.6, label="M0 目标")
        (self.l_m1_rpm,) = self.ax_rpm.plot([], [], color="#FF9500", lw=1.8, label="M1 RPM")
        (self.l_m1_tgt,) = self.ax_rpm.plot([], [], color="#FF9500", lw=1.1, ls="--", alpha=0.6, label="M1 目标")
        self.ax_rpm.legend(loc="upper left", ncol=4, frameon=False, fontsize=8, labelcolor=leg_col)

        (self.l_m0_iq,) = self.ax_cur.plot([], [], color="#34C759", lw=1.8, label="M0 Iq")
        (self.l_m0_id,) = self.ax_cur.plot([], [], color="#5856D6", lw=1.1, ls=":", label="M0 Id")
        (self.l_m1_iq,) = self.ax_cur.plot([], [], color="#FF2D55", lw=1.8, label="M1 Iq")
        (self.l_m1_id,) = self.ax_cur.plot([], [], color="#30B0C7", lw=1.1, ls=":", label="M1 Id")
        self.ax_cur.legend(loc="upper left", ncol=4, frameon=False, fontsize=8, labelcolor=leg_col)
        self.mon_fig.subplots_adjust(left=0.06, right=0.985, top=0.95, bottom=0.14, hspace=0.28)
        cv.addWidget(self.mon_canvas, 1)
        v.addWidget(chart_card, 1)
        return w

    def _make_settings_card(self, title: str, subtitle: str = "") -> tuple[QFrame, QFormLayout, QVBoxLayout]:
        card = QFrame()
        card.setObjectName("card")
        add_soft_shadow(card, self._t, blur=16, y_off=2)
        lv = QVBoxLayout(card)
        lv.setContentsMargins(16, 13, 16, 14)
        lv.setSpacing(8)
        lt = QLabel(title)
        lt.setObjectName("cardTitle")
        lv.addWidget(lt)
        if subtitle:
            ls = QLabel(subtitle)
            ls.setObjectName("cardMeta")
            ls.setWordWrap(True)
            lv.addWidget(ls)
        lv.addWidget(make_hairline())
        form = QFormLayout()
        form.setHorizontalSpacing(14)
        form.setVerticalSpacing(9)
        form.setLabelAlignment(Qt.AlignLeft | Qt.AlignVCenter)
        lv.addLayout(form)
        return card, form, lv

    def _build_config_tab(self) -> QWidget:
        w = QWidget()
        root = QVBoxLayout(w)
        root.setContentsMargins(16, 14, 16, 12)
        root.setSpacing(12)

        top = QHBoxLayout()
        top.setSpacing(8)
        lbl = QLabel("配置轴")
        lbl.setStyleSheet(f"color:{self._t['label_2']}; font-weight:600;")
        self.cmb_cfg_axis = QComboBox()
        self.cmb_cfg_axis.addItems(["M0", "M1"])
        b_read = QPushButton("读取全部参数")
        b_read.setObjectName("btnPrimary")
        b_read.clicked.connect(self._read_all_cfg)
        b_preset = QPushButton("填入 C2208 默认")
        b_preset.clicked.connect(self._fill_c2208_preset)
        b_fast_pos = QPushButton("填入脆爽位置参数 (14/20)")
        b_fast_pos.setToolTip("填入实测 0.44 s 零超调到位的 pos_kp=14, max_vel=20 rad/s")
        b_fast_pos.clicked.connect(self._fill_fast_pos)
        b_info = QPushButton("硬件 info")
        b_info.setObjectName("ghostBtn")
        b_info.clicked.connect(lambda: self.link.send_cmd("info"))
        b_diag = QPushButton("诊断 diag")
        b_diag.setObjectName("ghostBtn")
        b_diag.clicked.connect(lambda: self.link.send_cmd(f"diag {self.cmb_cfg_axis.currentIndex()}"))
        top.addWidget(lbl)
        top.addWidget(self.cmb_cfg_axis)
        top.addWidget(b_read)
        top.addWidget(b_preset)
        top.addWidget(b_fast_pos)
        top.addStretch()
        top.addWidget(b_info)
        top.addWidget(b_diag)
        root.addLayout(top)

        cols = QHBoxLayout()
        cols.setSpacing(14)

        grp_motor, fm, lm = self._make_settings_card(
            "电机基础参数",
            "保存至内部 Flash (0x0801D000)。修改基础参数会重置该轴的电角度零位与齿槽标定标记。",
        )
        self.sp_r = self._mk_spin(0.01, 200.0, 4, C2208_PRESET["phase_resistance_ohm"], 0.1)
        self.sp_ld = self._mk_spin(0.001, 100.0, 4, C2208_PRESET["ld_h"] * 1000.0, 0.1)
        self.sp_lq = self._mk_spin(0.001, 100.0, 4, C2208_PRESET["lq_h"] * 1000.0, 0.1)
        self.sp_flux = self._mk_spin(0.0, 1.0, 6, C2208_PRESET["flux_linkage_wb"], 0.0005)
        self.sp_pp = QSpinBox()
        self.sp_pp.setRange(1, 50)
        self.sp_pp.setValue(int(C2208_PRESET["pole_pairs"]))
        self.sp_ilim = self._mk_spin(0.05, 0.85, 3, C2208_PRESET["current_limit_a"], 0.05)

        fm.addRow("相电阻 Rs (Ω)", self.sp_r)
        fm.addRow("d 轴电感 Ld (mH)", self.sp_ld)
        fm.addRow("q 轴电感 Lq (mH)", self.sp_lq)
        fm.addRow("永磁磁链 ψf (Wb)", self.sp_flux)
        fm.addRow("极对数 (14P/2 = 7)", self.sp_pp)
        fm.addRow("最大相电流 (A, ≤0.85)", self.sp_ilim)

        m_btns = QHBoxLayout()
        b_stage = QPushButton("写入并保存到 Flash")
        b_stage.setObjectName("btnWarnSoft")
        b_stage.clicked.connect(self._save_motor_params)
        b_reload = QPushButton("重载")
        b_reload.clicked.connect(lambda: self.link.send_cmd(f"param reload {self.cmb_cfg_axis.currentIndex()}"))
        m_btns.addWidget(b_stage, 1)
        m_btns.addWidget(b_reload)
        fm.addRow(m_btns)

        self.lbl_calc_pi = QLabel("当前电流环 PI: kp_d/q = --, ki_d/q = -- · 零位: --")
        self.lbl_calc_pi.setWordWrap(True)
        self.lbl_calc_pi.setStyleSheet(
            f"background:{self._t['accent_tint']}; color:{self._t['accent_text']}; "
            f"border:1px solid {self._t['accent_tint_border']}; "
            "border-radius:9px; padding:10px 12px; font-size:11.5px;"
        )
        lm.addSpacing(4)
        lm.addWidget(self.lbl_calc_pi)

        ref_tile = QFrame()
        ref_tile.setObjectName("kpiTile")
        rl = QGridLayout(ref_tile)
        rl.setContentsMargins(12, 10, 12, 10)
        rl.setHorizontalSpacing(16)
        rl.setVerticalSpacing(6)
        ref_hdr = QLabel("实测硬件基线 · 东兴威 C2208")
        ref_hdr.setStyleSheet(f"color:{self._t['label_2']}; font-size:11px; font-weight:600;")
        rl.addWidget(ref_hdr, 0, 0, 1, 2)
        ref_items = [
            ("采样链路", "0.03 Ω · INA181A2 (G=50) · ±1.10 A FS"),
            ("PWM / ADC", "20 kHz · FOC_DUTY_MARGIN = 0.045 (91%)"),
            ("11.2 V 极速", "M0 ≈ 1058 RPM · M1 ≈ 1052 RPM"),
            ("Flash 分区", "Pages 29–31 · 0x0801D000 (12 KB)"),
            ("位置环参考", "默认 5 / 10 · 脆爽 14 / 20 (0.44 s)"),
            ("保护机制", "过流 20 kHz 实时关断 · 2.0 s 自动恢复"),
        ]
        for idx, (k, val) in enumerate(ref_items, start=1):
            kl = QLabel(k)
            kl.setObjectName("specKey")
            vl = QLabel(val)
            vl.setStyleSheet(f"color:{self._t['label']}; font-size:11.5px; font-weight:500;")
            rl.addWidget(kl, idx, 0)
            rl.addWidget(vl, idx, 1)
        rl.setColumnStretch(1, 1)
        lm.addSpacing(4)
        lm.addWidget(ref_tile)
        lm.addStretch(1)
        cols.addWidget(grp_motor, 1)

        right = QVBoxLayout()
        right.setSpacing(12)

        grp_tune, ft, _ = self._make_settings_card("速度环与齿槽前馈", "在线微调，不清除标定。")
        self.sp_skp = self._mk_spin(0.0, 5.0, 5, C2208_PRESET["speed_kp"], 0.002)
        self.sp_ski = self._mk_spin(0.0, 50.0, 4, C2208_PRESET["speed_ki"], 0.02)
        self.sp_cog = self._mk_spin(0.0, 2.0, 3, C2208_PRESET["cogging_gain"], 0.1)
        ft.addRow("速度 Kp [A/(rad/s)]", self.sp_skp)
        ft.addRow("速度 Ki [A/rad]", self.sp_ski)
        ft.addRow("齿槽前馈增益", self.sp_cog)
        b_tune = QPushButton("应用并保存调参")
        b_tune.setObjectName("btnTinted")
        b_tune.clicked.connect(self._apply_tune)
        ft.addRow(b_tune)
        right.addWidget(grp_tune)

        grp_joint, fj, _ = self._make_settings_card("关节位置环与传动比")
        self.sp_gr = self._mk_spin(0.01, 200.0, 3, 1.0, 0.5)
        self.sp_pkp = self._mk_spin(0.0, 200.0, 3, 5.0, 0.5)
        self.sp_mvel = self._mk_spin(0.1, 300.0, 2, 10.0, 1.0)
        fj.addRow("减速比 gear_ratio", self.sp_gr)
        fj.addRow("位置比例 pos_kp", self.sp_pkp)
        fj.addRow("限速 max_vel (rad/s)", self.sp_mvel)
        b_jsave = QPushButton("保存关节参数")
        b_jsave.clicked.connect(self._save_joint)
        fj.addRow(b_jsave)
        right.addWidget(grp_joint)

        grp_can, fc, _ = self._make_settings_card("FDCAN2 (1 Mbps Classic CAN)")
        self.sp_can_id = QSpinBox()
        self.sp_can_id.setRange(1, 127)
        self.sp_can_id.setValue(1)
        self.sp_can_to = QSpinBox()
        self.sp_can_to.setRange(0, 10000)
        self.sp_can_to.setSingleStep(50)
        self.sp_can_to.setValue(0)
        fc.addRow("节点 ID (1..127)", self.sp_can_id)
        fc.addRow("通信超时 ms (0=关)", self.sp_can_to)
        b_csave = QPushButton("保存 CAN 设置")
        b_csave.clicked.connect(self._save_can)
        fc.addRow(b_csave)
        right.addWidget(grp_can)

        cols.addLayout(right, 1)
        root.addLayout(cols)

        diag_card = QFrame()
        diag_card.setObjectName("card")
        add_soft_shadow(diag_card, self._t, blur=16, y_off=2)
        dv = QVBoxLayout(diag_card)
        dv.setContentsMargins(10, 8, 10, 8)
        self.lbl_diag_out = QPlainTextEdit()
        self.lbl_diag_out.setReadOnly(True)
        self.lbl_diag_out.setFont(QFont("Consolas", 9))
        self.lbl_diag_out.setMaximumHeight(110)
        self.lbl_diag_out.setPlaceholderText("info / diag / param show 诊断摘要将显示在这里...")
        dv.addWidget(self.lbl_diag_out)
        root.addWidget(diag_card)
        return w

    def _build_vofa_tab(self) -> QWidget:
        w = QWidget()
        root = QVBoxLayout(w)
        root.setContentsMargins(16, 14, 16, 12)
        root.setSpacing(12)

        top = QHBoxLayout()
        top.setSpacing(8)
        lbl = QLabel("采样轴")
        lbl.setStyleSheet(f"color:{self._t['label_2']}; font-weight:600;")
        self.cmb_vofa_ax = QComboBox()
        self.cmb_vofa_ax.addItems(["M0", "M1"])
        self.cmb_vofa_ax.currentIndexChanged.connect(self._on_vofa_axis_changed)
        b_start_vofa = QPushButton("开启 1 kHz 高速流")
        b_start_vofa.setObjectName("btnPrimary")
        b_start_vofa.clicked.connect(lambda: self.cmb_usb_mode.setCurrentIndex(2))
        b_clr = QPushButton("清空")
        b_clr.setObjectName("ghostBtn")
        b_clr.clicked.connect(self._clear_vofa)
        b_save = QPushButton("导出 CSV")
        b_save.setObjectName("ghostBtn")
        b_save.clicked.connect(self._export_vofa_csv)
        top.addWidget(lbl)
        top.addWidget(self.cmb_vofa_ax)
        top.addWidget(b_start_vofa)
        top.addStretch()
        top.addWidget(b_clr)
        top.addWidget(b_save)
        root.addLayout(top)

        chk_card = QFrame()
        chk_card.setObjectName("card")
        add_soft_shadow(chk_card, self._t, blur=14, y_off=2)
        chk_grid = QGridLayout(chk_card)
        chk_grid.setContentsMargins(14, 10, 14, 10)
        chk_grid.setHorizontalSpacing(10)
        chk_grid.setVerticalSpacing(6)
        self.vofa_checks: List[QCheckBox] = []
        default_on = {0, 1, 2, 6}
        for i, name in enumerate(VOFA_CHANNEL_NAMES):
            c = QCheckBox(f"CH{i} {name}")
            c.setChecked(i in default_on)
            self.vofa_checks.append(c)
            chk_grid.addWidget(c, i // 7, i % 7)
        root.addWidget(chk_card)

        osc_card = QFrame()
        osc_card.setObjectName("card")
        add_soft_shadow(osc_card, self._t, blur=16, y_off=2)
        ov = QVBoxLayout(osc_card)
        ov.setContentsMargins(12, 10, 12, 10)

        self.vofa_fig = Figure(figsize=(10, 4.8), facecolor=self._t["bg_cell"])
        self.vofa_canvas = FigureCanvas(self.vofa_fig)
        self.vofa_ax = self.vofa_fig.add_subplot(111)
        style_mpl_ax(self.vofa_ax, self._t, xlabel="采样序号 (1 kHz)")
        palette = [
            "#007AFF", "#FF9500", "#34C759", "#FF2D55", "#AF52DE", "#5856D6", "#30B0C7",
            "#FF3B30", "#32ADE6", "#A2845E", "#00C7BE", "#8E8E93", "#0066D6", "#D70015",
        ]
        self.vofa_lines = [
            self.vofa_ax.plot([], [], color=palette[i], lw=1.4, label=VOFA_CHANNEL_NAMES[i])[0]
            for i in range(14)
        ]
        self.vofa_fig.subplots_adjust(left=0.06, right=0.985, top=0.95, bottom=0.10)
        ov.addWidget(self.vofa_canvas, 1)
        root.addWidget(osc_card, 1)
        return w

    def _build_console_tab(self) -> QWidget:
        w = QWidget()
        root = QVBoxLayout(w)
        root.setContentsMargins(16, 14, 16, 12)
        root.setSpacing(10)

        quick = QHBoxLayout()
        quick.setSpacing(6)
        for cmd in ["info", "diag 0", "diag 1", "param show 0", "param show 1", "joint show 0", "can show"]:
            b = QPushButton(cmd)
            b.setObjectName("chipBtn")
            b.setStyleSheet("padding: 0px 10px; min-height: 27px;")
            b.clicked.connect(lambda _=False, c=cmd: self.link.send_cmd(c))
            quick.addWidget(b)
        b_clear = QPushButton("清空")
        b_clear.setObjectName("ghostBtn")
        b_clear.clicked.connect(lambda: self.txt_log.clear())
        quick.addStretch()
        quick.addWidget(b_clear)
        root.addLayout(quick)

        log_card = QFrame()
        log_card.setObjectName("card")
        add_soft_shadow(log_card, self._t, blur=16, y_off=2)
        lv = QVBoxLayout(log_card)
        lv.setContentsMargins(10, 10, 10, 10)
        self.txt_log = QPlainTextEdit()
        self.txt_log.setReadOnly(True)
        self.txt_log.setFont(QFont("Consolas", 9))
        self.txt_log.setMaximumBlockCount(1500)
        lv.addWidget(self.txt_log)
        root.addWidget(log_card, 1)

        send_row = QHBoxLayout()
        send_row.setSpacing(8)
        self.edt_cmd = HistoryLineEdit(self.cmd_history)
        self.edt_cmd.setPlaceholderText("输入命令（例如 speed 0 300 / iq 0 0.2 / param show 0），↑↓ 历史，回车发送")
        self.edt_cmd.returnPressed.connect(self._send_console_cmd)
        b_send = QPushButton("发送")
        b_send.setObjectName("btnPrimary")
        b_send.clicked.connect(self._send_console_cmd)
        send_row.addWidget(self.edt_cmd, 1)
        send_row.addWidget(b_send)
        root.addLayout(send_row)
        return w

    @staticmethod
    def _mk_spin(lo: float, hi: float, dec: int, val: float, step: float) -> QDoubleSpinBox:
        s = QDoubleSpinBox()
        s.setRange(lo, hi)
        s.setDecimals(dec)
        s.setSingleStep(step)
        s.setValue(val)
        return s

    # ---------------- Actions ----------------
    def _refresh_devices(self) -> None:
        self.cmb_dev.clear()
        devs = FocLink.list_devices()
        if not devs:
            self.cmb_dev.addItem("未发现设备")
        else:
            for vid, pid, label in devs:
                self.cmb_dev.addItem(label, (vid, pid))

    def _set_conn_button_style(self, connected: bool) -> None:
        self.btn_conn.setText("断开" if connected else "连接")
        obj = "ghostBtn" if connected else "btnPrimary"
        self.btn_conn.setObjectName(obj)
        self.btn_conn.style().unpolish(self.btn_conn)
        self.btn_conn.style().polish(self.btn_conn)

    def _toggle_connect(self) -> None:
        if self.link.connected and not self.link.demo_mode:
            self.link.disconnect()
            set_badge(self.lbl_conn, "● 未连接", "badgeIdle")
            self._set_conn_button_style(False)
            return
        data = self.cmb_dev.currentData()
        vid, pid = data if data else (0xCAFE, 0x40A4)
        ok, msg = self.link.connect(vid, pid)
        self._append_log(msg)
        if ok:
            set_badge(self.lbl_conn, "● 已连接", "badgeOk")
            self._set_conn_button_style(True)
            self.cmb_usb_mode.blockSignals(True)
            self.cmb_usb_mode.setCurrentIndex(0)
            self.cmb_usb_mode.blockSignals(False)
        else:
            QMessageBox.warning(self, "连接提示", msg)

    def _start_demo(self) -> None:
        ok, msg = self.link.connect_demo()
        if ok:
            set_badge(self.lbl_conn, "● 演示模式", "badgeWarn")
            self._set_conn_button_style(False)
            self._append_log(msg)

    def _on_usb_mode_changed(self, idx: int) -> None:
        mode = {0: "host", 1: "config", 2: "vofa"}[idx]
        self.link.set_mode(mode)

    def _on_vofa_axis_changed(self, idx: int) -> None:
        self.link.vofa_axis = idx
        if self.link.connected:
            self.link.send_cmd(f"vofa axis {idx}")

    def _estop_all(self) -> None:
        self.link.send_cmd("enable 0 0")
        self.link.send_cmd("enable 1 0")
        self._append_log("已发送双轴紧急停机指令")

    def _toggle_pause(self) -> None:
        self.paused = not self.paused
        self.btn_pause.setText("继续" if self.paused else "暂停")

    def _clear_plots(self) -> None:
        for h in self.hist:
            for dq in h.values():
                dq.clear()

    def _clear_vofa(self) -> None:
        self.vofa_t.clear()
        for dq in self.vofa_ch:
            dq.clear()
        self.vofa_count = 0

    def _read_all_cfg(self) -> None:
        ax = self.cmb_cfg_axis.currentIndex()
        self.link.send_cmd(f"param show {ax}")
        self.link.send_cmd(f"joint show {ax}")
        self.link.send_cmd("can show")

    def _fill_c2208_preset(self) -> None:
        self.sp_r.setValue(C2208_PRESET["phase_resistance_ohm"])
        self.sp_ld.setValue(C2208_PRESET["ld_h"] * 1000.0)
        self.sp_lq.setValue(C2208_PRESET["lq_h"] * 1000.0)
        self.sp_flux.setValue(C2208_PRESET["flux_linkage_wb"])
        self.sp_pp.setValue(int(C2208_PRESET["pole_pairs"]))
        self.sp_ilim.setValue(C2208_PRESET["current_limit_a"])
        self.sp_skp.setValue(C2208_PRESET["speed_kp"])
        self.sp_ski.setValue(C2208_PRESET["speed_ki"])
        self.sp_cog.setValue(C2208_PRESET["cogging_gain"])
        self.lbl_diag_out.appendPlainText("已填入东兴威 C2208 (120KV, 7PP, 10.6Ω, 5.3mH) 默认参数。")

    def _fill_fast_pos(self) -> None:
        self.sp_pkp.setValue(14.0)
        self.sp_mvel.setValue(20.0)
        self.lbl_diag_out.appendPlainText("已填入位置环推荐参数 (pos_kp=14, max_vel=20 rad/s)，点击保存关节参数生效。")

    def _save_motor_params(self) -> None:
        ax = self.cmb_cfg_axis.currentIndex()
        ret = QMessageBox.question(
            self,
            "保存电机参数",
            f"保存 M{ax} 基础电机参数到内部 Flash 会重置该轴的零位与齿槽标定标记。\n保存后请重新执行完整标定。确认继续？",
            QMessageBox.Yes | QMessageBox.No,
            QMessageBox.No,
        )
        if ret != QMessageBox.Yes:
            return
        cmds = [
            f"param set {ax} phase_resistance_ohm {self.sp_r.value():.6g}",
            f"param set {ax} ld_h {self.sp_ld.value() / 1000.0:.6g}",
            f"param set {ax} lq_h {self.sp_lq.value() / 1000.0:.6g}",
            f"param set {ax} flux_linkage_wb {self.sp_flux.value():.6g}",
            f"param set {ax} pole_pairs {self.sp_pp.value()}",
            f"param set {ax} current_limit_a {self.sp_ilim.value():.6g}",
            f"param save {ax}",
        ]
        for c in cmds:
            self.link.send_cmd(c)
            time.sleep(0.025)

    def _apply_tune(self) -> None:
        ax = self.cmb_cfg_axis.currentIndex()
        self.link.send_cmd(
            f"tune {ax} {self.sp_skp.value():.6g} {self.sp_ski.value():.6g} {self.sp_cog.value():.6g}"
        )

    def _save_joint(self) -> None:
        ax = self.cmb_cfg_axis.currentIndex()
        self.link.send_cmd(f"joint set {ax} gear_ratio {self.sp_gr.value():.6g}")
        time.sleep(0.02)
        self.link.send_cmd(f"joint set {ax} pos_kp {self.sp_pkp.value():.6g}")
        time.sleep(0.02)
        self.link.send_cmd(f"joint set {ax} max_vel_rad_s {self.sp_mvel.value():.6g}")
        time.sleep(0.02)
        self.link.send_cmd(f"joint save {ax}")

    def _save_can(self) -> None:
        self.link.send_cmd(f"can set id {self.sp_can_id.value()}")
        time.sleep(0.02)
        self.link.send_cmd(f"can set timeout {self.sp_can_to.value()}")
        time.sleep(0.02)
        self.link.send_cmd("can save")

    def _send_console_cmd(self) -> None:
        cmd = self.edt_cmd.text().strip()
        if not cmd:
            return
        self.edt_cmd.record(cmd)
        self.link.send_cmd(cmd)
        self.edt_cmd.clear()

    def _poll_diag(self) -> None:
        if self.link.connected and self.link.usb_mode == "host":
            self.link.send_cmd("diag 0")
            self.link.send_cmd("diag 1")

    def _append_log(self, text: str) -> None:
        ts = time.strftime("%H:%M:%S")
        self.txt_log.appendPlainText(f"[{ts}] {text}")

    # ---------------- Event pump & drawing ----------------
    def _on_tick(self) -> None:
        need_mon_draw = False
        need_vofa_draw = False
        processed = 0
        while processed < 500:
            try:
                kind, payload = self.link.events.get_nowait()
            except Exception:
                break
            processed += 1

            if kind == "telemetry":
                t: AxisTelemetry = payload  # type: ignore[assignment]
                if t.axis in (0, 1):
                    (self.card_m0 if t.axis == 0 else self.card_m1).update_telemetry(t)
                    if not self.paused:
                        h = self.hist[t.axis]
                        h["t"].append(t.timestamp - self.start_time)
                        h["rpm"].append(t.rpm)
                        h["target"].append(t.target_rpm)
                        h["iq"].append(t.iq_a)
                        h["id"].append(t.id_a)
                        h["vbus"].append(t.vbus)
                        need_mon_draw = True
            elif kind == "vofa":
                f: VofaFrame = payload  # type: ignore[assignment]
                if not self.paused:
                    self.vofa_t.append(self.vofa_count)
                    self.vofa_count += 1
                    for i in range(14):
                        self.vofa_ch[i].append(f.channels[i])
                    need_vofa_draw = True
            elif kind == "log":
                self._append_log(str(payload))
            elif kind == "info":
                s = str(payload)
                kv = parse_kv_tokens(s)
                if kv.get("board"):
                    short = (
                        f"{kv.get('board', 'FOC_LL')} · {kv.get('fw', '')} · "
                        f"采样 {kv.get('shunt_ohm', '0.0300')} Ω · G={kv.get('ina_gain', '50')} · "
                        f"满量程 ±{kv.get('i_fs_a', '1.100')} A · 限流 {kv.get('i_max_cfg_a', '0.850')} A"
                    )
                    self.lbl_info.setText(short)
                else:
                    self.lbl_info.setText(s.replace("OK ", ""))
                self.lbl_info.setToolTip(s)
                self.lbl_diag_out.appendPlainText(s)
            elif kind == "diag":
                s = str(payload)
                self.lbl_diag_out.appendPlainText(s)
                kv = parse_kv_tokens(s)
                try:
                    ax = int(kv.get("axis", "-1"))
                    if ax in (0, 1):
                        (self.card_m0 if ax == 0 else self.card_m1).update_enc_diag(
                            kv.get("enc_st", "?"), kv.get("mag", "?"), kv.get("nflt", "0")
                        )
                except ValueError:
                    pass
            elif kind == "param_dump":
                self._apply_param_dump(payload)  # type: ignore[arg-type]
            elif kind == "joint":
                kv = parse_kv_tokens(str(payload))
                if "gear_ratio" in kv:
                    self.sp_gr.setValue(float(kv["gear_ratio"]))
                if "pos_kp" in kv:
                    self.sp_pkp.setValue(float(kv["pos_kp"]))
                if "max_vel_rad_s" in kv:
                    self.sp_mvel.setValue(float(kv["max_vel_rad_s"]))
                self.lbl_diag_out.appendPlainText(str(payload))
            elif kind == "can":
                kv = parse_kv_tokens(str(payload))
                if "id" in kv:
                    self.sp_can_id.setValue(int(kv["id"]))
                if "timeout_ms" in kv:
                    self.sp_can_to.setValue(int(kv["timeout_ms"]))
                self.lbl_diag_out.appendPlainText(str(payload))
            elif kind == "progress":
                self.lbl_progress.setVisible(True)
                self.lbl_progress.setText(f"正在标定中 · {payload}")
            elif kind == "reply":
                s = str(payload)
                if "CALIBRAT" in s or s.startswith("ERR"):
                    self.lbl_progress.setVisible(False)
                self.lbl_diag_out.appendPlainText(s)
            elif kind == "error":
                self._append_log(str(payload))
                set_badge(self.lbl_conn, "● 已断开", "badgeErr")
                self._set_conn_button_style(False)
                self.link.disconnect()

        cur_page = self.pages.currentIndex()
        if need_mon_draw and cur_page == 0:
            self._redraw_monitor()
        if need_vofa_draw and cur_page == 2:
            self._redraw_vofa()

    def _apply_param_dump(self, lines: List[str]) -> None:
        kv: Dict[str, str] = {}
        for ln in lines:
            if "=" in ln and not ln.startswith("OK "):
                k, v = ln.split("=", 1)
                kv[k] = v
        try:
            if "phase_resistance_ohm" in kv:
                self.sp_r.setValue(float(kv["phase_resistance_ohm"]))
            if "ld_h" in kv:
                self.sp_ld.setValue(float(kv["ld_h"]) * 1000.0)
            if "lq_h" in kv:
                self.sp_lq.setValue(float(kv["lq_h"]) * 1000.0)
            if "flux_linkage_wb" in kv:
                self.sp_flux.setValue(float(kv["flux_linkage_wb"]))
            if "pole_pairs" in kv:
                self.sp_pp.setValue(int(float(kv["pole_pairs"])))
            if "current_limit_a" in kv:
                self.sp_ilim.setValue(float(kv["current_limit_a"]))
            if "speed_kp" in kv:
                self.sp_skp.setValue(float(kv["speed_kp"]))
            if "speed_ki" in kv:
                self.sp_ski.setValue(float(kv["speed_ki"]))
            if "cogging_gain" in kv:
                self.sp_cog.setValue(float(kv["cogging_gain"]))
            self.lbl_calc_pi.setText(
                f"当前生效 PI: kp_d={kv.get('kp_d','--')}, ki_d={kv.get('ki_d','--')}, "
                f"kp_q={kv.get('kp_q','--')}, ki_q={kv.get('ki_q','--')} · "
                f"方向 {kv.get('encoder_direction','--')} · 零位 {kv.get('electrical_zero_rad','--')} rad"
            )
            self.lbl_diag_out.appendPlainText("\n".join(lines[:4]) + " ... (已同步到输入框)")
        except ValueError:
            pass

    def _redraw_monitor(self) -> None:
        win_sec = [2.0, 5.0, 15.0][self.cmb_win.currentIndex()]
        t_max = 0.0
        for h in self.hist:
            if h["t"]:
                t_max = max(t_max, h["t"][-1])
        t_min = max(0.0, t_max - win_sec)

        pairs = [
            (0, self.chk_m0.isChecked(), self.l_m0_rpm, self.l_m0_tgt, self.l_m0_iq, self.l_m0_id),
            (1, self.chk_m1.isChecked(), self.l_m1_rpm, self.l_m1_tgt, self.l_m1_iq, self.l_m1_id),
        ]
        for ax_idx, vis, lr, lt, liq, lid in pairs:
            h = self.hist[ax_idx]
            if vis and len(h["t"]) > 1:
                ts = np.asarray(h["t"])
                lr.set_data(ts, np.asarray(h["rpm"]))
                lt.set_data(ts, np.asarray(h["target"]))
                liq.set_data(ts, np.asarray(h["iq"]))
                lid.set_data(ts, np.asarray(h["id"]))
            else:
                lr.set_data([], [])
                lt.set_data([], [])
                liq.set_data([], [])
                lid.set_data([], [])

        self.ax_rpm.set_xlim(t_min, max(t_min + win_sec, t_max + 0.05))
        self.ax_rpm.relim()
        self.ax_rpm.autoscale_view(scalex=False, scaley=True)
        self.ax_cur.relim()
        self.ax_cur.autoscale_view(scalex=False, scaley=True)
        self.mon_canvas.draw_idle()

    def _redraw_vofa(self) -> None:
        if len(self.vofa_t) < 2:
            return
        xs = np.asarray(self.vofa_t)
        any_on = False
        active_handles = []
        for i, chk in enumerate(self.vofa_checks):
            if chk.isChecked():
                self.vofa_lines[i].set_data(xs, np.asarray(self.vofa_ch[i]))
                active_handles.append(self.vofa_lines[i])
                any_on = True
            else:
                self.vofa_lines[i].set_data([], [])
        if any_on:
            self.vofa_ax.set_xlim(xs[0], xs[-1])
            self.vofa_ax.relim()
            self.vofa_ax.autoscale_view(scalex=False, scaley=True)
            self.vofa_ax.legend(
                handles=active_handles,
                loc="upper left",
                ncol=4,
                frameon=False,
                fontsize=8,
                labelcolor=self._t["label"],
            )
        self.vofa_canvas.draw_idle()

    def _export_host_csv(self) -> None:
        path, _ = QFileDialog.getSaveFileName(self, "导出遥测 CSV", "foc_telemetry.csv", "CSV (*.csv)")
        if not path:
            return
        with open(path, "w", newline="", encoding="utf-8") as fp:
            wr = csv.writer(fp)
            wr.writerow(["axis", "time_s", "rpm", "target_rpm", "iq_a", "id_a", "vbus_v"])
            for ax in (0, 1):
                h = self.hist[ax]
                for row in zip(h["t"], h["rpm"], h["target"], h["iq"], h["id"], h["vbus"]):
                    wr.writerow([ax, *row])
        self._append_log(f"已导出 CSV: {path}")

    def _export_vofa_csv(self) -> None:
        path, _ = QFileDialog.getSaveFileName(self, "导出 VOFA 波形 CSV", "foc_vofa.csv", "CSV (*.csv)")
        if not path:
            return
        with open(path, "w", newline="", encoding="utf-8") as fp:
            wr = csv.writer(fp)
            wr.writerow(["idx", *VOFA_CHANNEL_NAMES])
            for k in range(len(self.vofa_t)):
                wr.writerow([self.vofa_t[k], *(self.vofa_ch[i][k] for i in range(14))])
        self._append_log(f"已导出 VOFA CSV: {path}")

    def closeEvent(self, event) -> None:
        self.link.disconnect()
        super().closeEvent(event)


def main() -> None:
    app = QApplication(sys.argv)
    app.setAttribute(Qt.AA_UseHighDpiPixmaps, True)
    tokens = DARK_TOKENS if ("--dark" in sys.argv or detect_os_dark_mode()) else LIGHT_TOKENS
    icons = _render_ui_icons(tokens)
    app.setStyleSheet(build_qss(tokens, icons))
    win = MainWindow(tokens)
    if "--demo" in sys.argv:
        win._start_demo()
    win.show()
    sys.exit(app.exec_())


if __name__ == "__main__":
    main()

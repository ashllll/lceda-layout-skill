"""FOC_LL WinUSB communication protocol, telemetry parser, and demo simulator.

Matches G474 FOC_LL firmware (App/comm/usb_hostif.c + command.c + App/Usb/usb_descriptors.c):
- WinUSB bulk interface: VID=0xCAFE, PID=0x40A4, EP_OUT=0x01, EP_IN=0x81, MPS=64
- Three modes:
  * VOFA JustFloat (1 kHz binary: 14 x float32 + 00 00 80 7F tail = 60 bytes)
  * Config mode (`config on`) — text request/reply, no periodic telemetry
  * Host mode (`host on`) — text commands + 50 Hz `T ...` dual-axis telemetry
"""

from __future__ import annotations

import math
import queue
import struct
import threading
import time
from dataclasses import dataclass, field
from typing import Callable, Dict, List, Optional, Tuple

DEFAULT_VID = 0xCAFE
DEFAULT_PID = 0x40A4
EP_OUT = 0x01
EP_IN = 0x81
VOFA_TAIL = b"\x00\x00\x80\x7f"
VOFA_CHANNELS = 14
VOFA_FRAME_BYTES = VOFA_CHANNELS * 4 + 4  # 60 bytes

VOFA_CHANNEL_NAMES = [
    "Ia (A)",
    "Ib (A)",
    "Ic (A)",
    "Speed (RPM)",
    "Vbus (V)",
    "Id (A)",
    "Iq (A)",
    "Vd (V)",
    "Vq (V)",
    "Vlim / JPos",
    "Angle° / JRef",
    "Axis",
    "M0 Run",
    "M1 Run",
]

# Matches App/board/motor_hw.h + usb_hostif.c (DRV8313 + INA181A2 + AS5600)
FAULT_BITS = [
    (0x001, "电流ADC错误"),
    (0x002, "采样超时"),
    (0x004, "相电流过流"),
    (0x008, "母线欠/过压"),
    (0x010, "DRV8313 nFAULT故障"),
    (0x020, "保留故障"),
    (0x040, "母线采样无效"),
    (0x080, "AS5600编码器错误/未接"),
    (0x100, "故障锁存"),
]

# DONGXINGWEI C2208 (120KV, 14N12P, star-connected) defaults matching foc_board_config.h
# R_shunt=0.03 Ω, INA181A2 G=50 V/V -> ±1.10 A full-scale, max current_limit_a=0.85 A
C2208_PRESET = {
    "phase_resistance_ohm": 10.6,
    "ld_h": 0.0053,
    "lq_h": 0.0053,
    "flux_linkage_wb": 0.006563,
    "pole_pairs": 7,
    "current_limit_a": 0.75,
    "speed_kp": 0.015,
    "speed_ki": 0.15,
    "cogging_gain": 1.0,
}

MODE_NAMES = {0: "电流(Iq)", 1: "速度(RPM)", 2: "位置(rad)"}


def decode_faults(mask: int) -> str:
    if mask == 0:
        return "正常"
    if mask == 0xFFFFFFFF:
        return "等待采样"
    parts = [label for bit, label in FAULT_BITS if mask & bit]
    return " | ".join(parts) if parts else f"0x{mask:X}"


@dataclass
class AxisTelemetry:
    axis: int = 0
    running: bool = False
    calibrated: bool = False
    faults: int = 0
    rpm: float = float("nan")
    target_rpm: float = 0.0
    mech_deg: float = float("nan")
    vbus: float = float("nan")
    id_a: float = float("nan")
    iq_a: float = float("nan")
    control_mode: int = 0
    joint_pos: float = float("nan")
    joint_vel: float = float("nan")
    iq_ref: float = float("nan")
    pos_valid: bool = False
    timestamp: float = field(default_factory=time.time)


@dataclass
class VofaFrame:
    channels: List[float]
    timestamp: float = field(default_factory=time.time)


def parse_telemetry_line(line: str) -> Optional[AxisTelemetry]:
    parts = line.strip().split()
    if len(parts) < 16 or parts[0] != "T":
        return None
    try:
        return AxisTelemetry(
            axis=int(parts[1]),
            running=(int(parts[2]) != 0),
            calibrated=(int(parts[3]) != 0),
            faults=int(parts[4]),
            rpm=float(parts[5]),
            target_rpm=float(parts[6]),
            mech_deg=float(parts[7]),
            vbus=float(parts[8]),
            id_a=float(parts[9]),
            iq_a=float(parts[10]),
            control_mode=int(parts[11]),
            joint_pos=float(parts[12]),
            joint_vel=float(parts[13]),
            iq_ref=float(parts[14]),
            pos_valid=(int(parts[15]) != 0),
        )
    except ValueError:
        return None


def parse_kv_tokens(line: str) -> Dict[str, str]:
    out: Dict[str, str] = {}
    for tok in line.strip().split():
        if "=" in tok:
            k, v = tok.split("=", 1)
            out[k] = v
    return out


class FocLink:
    """Thread-safe WinUSB link with optional built-in C2208 simulation mode."""

    def __init__(self) -> None:
        self.vid = DEFAULT_VID
        self.pid = DEFAULT_PID
        self.connected = False
        self.demo_mode = False
        self.usb_mode = "host"  # "host" | "config" | "vofa"
        self.vofa_axis = 0

        self._dev = None
        self._stop_evt = threading.Event()
        self._rx_thread: Optional[threading.Thread] = None
        self._tx_lock = threading.Lock()
        self._rx_text_buf = bytearray()
        self._rx_bin_buf = bytearray()
        self._in_param_dump = False
        self._param_lines: List[str] = []

        # Event queue consumed by the Qt UI timer
        self.events: "queue.Queue[Tuple[str, object]]" = queue.Queue(maxsize=4096)

        # Demo simulation state
        self._sim_t = 0.0
        self._sim_axes = [
            {
                "running": False,
                "cal": True,
                "mode": 1,
                "rpm": 0.0,
                "target_rpm": 0.0,
                "iq": 0.0,
                "id": 0.0,
                "iq_ref": 0.0,
                "angle_rad": 0.0,
                "pos_rad": 0.0,
                "target_pos": 0.0,
                "params": dict(C2208_PRESET),
                "joint": {"gear_ratio": 1.0, "pos_kp": 5.0, "max_vel_rad_s": 10.0},
            }
            for _ in range(2)
        ]
        self._sim_can = {"id": 1, "timeout_ms": 0}

    def _emit(self, kind: str, payload: object) -> None:
        try:
            self.events.put_nowait((kind, payload))
        except queue.Full:
            # Drop oldest sample to keep UI responsive
            try:
                self.events.get_nowait()
                self.events.put_nowait((kind, payload))
            except queue.Empty:
                pass

    @staticmethod
    def list_devices() -> List[Tuple[int, int, str]]:
        """Return matching USB devices (VID, PID, label)."""
        results: List[Tuple[int, int, str]] = []
        try:
            import libusb_package
            import usb.core

            backend = libusb_package.get_libusb1_backend()
            for dev in usb.core.find(find_all=True, idVendor=DEFAULT_VID, idProduct=DEFAULT_PID, backend=backend) or []:
                try:
                    prod = usb.util.get_string(dev, dev.iProduct) if dev.iProduct else "G474 Dual FOC"
                except Exception:
                    prod = "G474 Dual FOC"
                results.append((dev.idVendor, dev.idProduct, f"{prod} ({dev.idVendor:04X}:{dev.idProduct:04X})"))
        except Exception:
            pass
        return results

    def connect(self, vid: int = DEFAULT_VID, pid: int = DEFAULT_PID) -> Tuple[bool, str]:
        self.disconnect()
        self.vid, self.pid = vid, pid
        try:
            import libusb_package
            import usb.core
            import usb.util

            backend = libusb_package.get_libusb1_backend()
            dev = usb.core.find(idVendor=vid, idProduct=pid, backend=backend)
            if dev is None:
                return False, f"未检测到设备 {vid:04X}:{pid:04X}（请检查 Type-C 供电/WinUSB 驱动，或点击“离线演示”）"

            try:
                dev.set_configuration()
            except usb.core.USBError:
                pass
            usb.util.claim_interface(dev, 0)

            self._dev = dev
            self.demo_mode = False
            self.connected = True
            self.usb_mode = "host"
            self._rx_text_buf.clear()
            self._rx_bin_buf.clear()
            self._in_param_dump = False
            self._stop_evt.clear()
            self._rx_thread = threading.Thread(target=self._rx_loop, daemon=True)
            self._rx_thread.start()

            self.send_cmd("host on")
            time.sleep(0.05)
            self.send_cmd("info")
            return True, f"已连接 WinUSB {vid:04X}:{pid:04X}"
        except Exception as exc:
            self._dev = None
            self.connected = False
            return False, f"USB 打开失败: {exc}"

    def connect_demo(self) -> Tuple[bool, str]:
        self.disconnect()
        self.demo_mode = True
        self.connected = True
        self.usb_mode = "host"
        self._stop_evt.clear()
        self._rx_thread = threading.Thread(target=self._demo_loop, daemon=True)
        self._rx_thread.start()
        self._emit("log", "RX << OK HOST 1 (离线演示模式)")
        self._emit(
            "info",
            "OK board=FOC_LL fw=2.0.0-FOC_LL hw=DRV8313+INA181A2+AS5600(I2C1/3)+InternalFlash motor=C2208-120KV shunt_ohm=0.0300 ina_gain=50 i_fs_a=1.100 i_max_cfg_a=0.850 pwm_hz=20000 bw_hz=400.0",
        )
        return True, "已进入 C2208 离线演示模式"

    def disconnect(self) -> None:
        self._stop_evt.set()
        if self._rx_thread and self._rx_thread.is_alive():
            self._rx_thread.join(timeout=0.5)
        self._rx_thread = None
        if self._dev is not None:
            try:
                import usb.util

                usb.util.release_interface(self._dev, 0)
                usb.util.dispose_resources(self._dev)
            except Exception:
                pass
            self._dev = None
        self.connected = False
        self.demo_mode = False

    def set_mode(self, mode: str) -> None:
        if not self.connected:
            return
        if mode == "host":
            self.usb_mode = "host"
            self.send_cmd("host on")
        elif mode == "config":
            self.usb_mode = "config"
            self.send_cmd("config on")
        elif mode == "vofa":
            self.usb_mode = "vofa"
            self._rx_bin_buf.clear()
            self.send_cmd(f"vofa axis {self.vofa_axis}")
            self.send_cmd("host off")

    def send_cmd(self, cmd: str) -> bool:
        cmd = cmd.strip()
        if not cmd or not self.connected:
            return False
        self._emit("log", f"TX >> {cmd}")
        if self.demo_mode:
            self._handle_demo_cmd(cmd)
            return True
        if self._dev is None:
            return False
        data = (cmd + "\n").encode("ascii", errors="ignore")
        try:
            with self._tx_lock:
                for off in range(0, len(data), 64):
                    self._dev.write(EP_OUT, data[off : off + 64], timeout=200)
            return True
        except Exception as exc:
            self._emit("log", f"ERR TX: {exc}")
            self._emit("error", f"USB 写入失败: {exc}")
            return False

    def _rx_loop(self) -> None:
        import usb.core

        while not self._stop_evt.is_set() and self._dev is not None:
            try:
                raw = bytes(self._dev.read(EP_IN, 64, timeout=80))
            except usb.core.USBTimeoutError:
                continue
            except Exception as exc:
                if not self._stop_evt.is_set():
                    self._emit("error", f"USB 已断开: {exc}")
                break
            if not raw:
                continue
            if self.usb_mode == "vofa":
                self._consume_vofa(raw)
            else:
                self._consume_text(raw)

    def _consume_vofa(self, data: bytes) -> None:
        self._rx_bin_buf.extend(data)
        while len(self._rx_bin_buf) >= VOFA_FRAME_BYTES:
            idx = self._rx_bin_buf.find(VOFA_TAIL)
            if idx < 0:
                if len(self._rx_bin_buf) > 512:
                    del self._rx_bin_buf[:-3]
                break
            frame_end = idx + 4
            if frame_end < VOFA_FRAME_BYTES:
                # Could be a text reply (e.g., OK WAVEFORM) before the first binary frame
                prefix = bytes(self._rx_bin_buf[:frame_end])
                if b"OK " in prefix or b"ERR " in prefix:
                    self._emit("log", f"RX << {prefix.decode('ascii', errors='ignore').strip()}")
                del self._rx_bin_buf[:frame_end]
                continue
            payload = bytes(self._rx_bin_buf[idx - VOFA_CHANNELS * 4 : idx])
            del self._rx_bin_buf[:frame_end]
            vals = list(struct.unpack("<14f", payload))
            self._emit("vofa", VofaFrame(channels=vals))

    def _consume_text(self, data: bytes) -> None:
        self._rx_text_buf.extend(data)
        while True:
            nl = self._rx_text_buf.find(b"\n")
            if nl < 0:
                if len(self._rx_text_buf) > 4096:
                    self._rx_text_buf.clear()
                break
            line_bytes = bytes(self._rx_text_buf[:nl]).replace(b"\r", b"")
            del self._rx_text_buf[: nl + 1]
            # Filter out stray JustFloat tail bytes right after switching from VOFA mode
            if VOFA_TAIL in line_bytes:
                continue
            try:
                line = line_bytes.decode("ascii", errors="ignore").strip()
            except Exception:
                continue
            if not line:
                continue
            if line.startswith("T "):
                tel = parse_telemetry_line(line)
                if tel is not None:
                    self._emit("telemetry", tel)
                continue
            self._emit("log", f"RX << {line}")
            self._route_reply_line(line)

    def _route_reply_line(self, line: str) -> None:
        if self._in_param_dump:
            self._param_lines.append(line)
            if line == "END":
                self._emit("param_dump", list(self._param_lines))
                self._in_param_dump = False
                self._param_lines.clear()
            return
        if line.startswith("OK axis=") and "tuning_saved=" in line:
            self._in_param_dump = True
            self._param_lines = [line]
        elif line.startswith("OK board="):
            self._emit("info", line)
        elif line.startswith("OK axis=") and "gear_ratio=" in line:
            self._emit("joint", line)
        elif line.startswith("OK axis=") and "temp_c=" in line:
            self._emit("thermal", line)
        elif line.startswith("OK axis=") and "init_stage=" in line:
            self._emit("diag", line)
        elif line.startswith("OK id="):
            self._emit("can", line)
        elif line.startswith("P CALIBRATION"):
            self._emit("progress", line)
        elif line.startswith("OK ") or line == "OK" or line.startswith("ERR"):
            self._emit("reply", line)

    # ---------------- Built-in C2208 demo simulator ----------------
    def _handle_demo_cmd(self, cmd: str) -> None:
        parts = cmd.split()
        if not parts:
            return
        op = parts[0]
        if cmd == "info":
            self._emit(
                "info",
                "OK board=FOC_LL fw=2.0.0-FOC_LL hw=DRV8313+INA181A2+AS5600(I2C1/3)+InternalFlash motor=C2208-120KV shunt_ohm=0.0300 ina_gain=50 i_fs_a=1.100 i_max_cfg_a=0.850 pwm_hz=20000 bw_hz=400.0",
            )
        elif cmd == "host on":
            self.usb_mode = "host"
            self._emit("log", "RX << OK HOST 1")
        elif cmd == "config on":
            self.usb_mode = "config"
            self._emit("log", "RX << OK CONFIG")
        elif cmd in ("host off", "config off"):
            self.usb_mode = "vofa"
            self._emit("log", "RX << OK WAVEFORM")
        elif op == "vofa" and len(parts) == 3 and parts[1] == "axis":
            self.vofa_axis = int(parts[2])
            self._emit("log", f"RX << OK VOFA_AXIS {self.vofa_axis}")
        elif op == "enable" and len(parts) == 3:
            ax, en = int(parts[1]), int(parts[2])
            self._sim_axes[ax]["running"] = (en == 1)
            if en == 0:
                self._sim_axes[ax]["target_rpm"] = 0.0
                self._sim_axes[ax]["iq_ref"] = 0.0
            self._emit("log", f"RX << OK ENABLE axis={ax} state={en}")
            self._emit("reply", f"OK ENABLE axis={ax} state={en}")
        elif op == "stop" and len(parts) == 2:
            ax = int(parts[1])
            self._sim_axes[ax]["running"] = False
            self._sim_axes[ax]["iq_ref"] = 0.0
            self._emit("reply", "OK")
        elif op == "speed" and len(parts) == 3:
            ax, rpm = int(parts[1]), float(parts[2])
            self._sim_axes[ax]["mode"] = 1
            self._sim_axes[ax]["target_rpm"] = rpm
            self._emit("reply", "OK")
        elif op == "iq" and len(parts) == 3:
            ax, iq = int(parts[1]), float(parts[2])
            self._sim_axes[ax]["mode"] = 0
            self._sim_axes[ax]["iq_ref"] = max(-1.0, min(1.0, iq))
            self._emit("reply", "OK")
        elif op == "id" and len(parts) == 3:
            ax, id_a = int(parts[1]), float(parts[2])
            self._sim_axes[ax]["mode"] = 0
            self._sim_axes[ax]["id"] = max(-1.0, min(1.0, id_a))
            self._emit("reply", "OK")
        elif op == "position" and len(parts) == 3:
            ax, p = int(parts[1]), float(parts[2])
            self._sim_axes[ax]["mode"] = 2
            self._sim_axes[ax]["target_pos"] = p
            self._emit("reply", "OK")
        elif op == "zero" and len(parts) == 2:
            ax = int(parts[1])
            self._sim_axes[ax]["pos_rad"] = 0.0
            self._sim_axes[ax]["target_pos"] = 0.0
            self._emit("reply", "OK")
        elif op == "diag" and len(parts) == 2:
            ax = int(parts[1])
            st = self._sim_axes[ax]
            raw = int((st["angle_rad"] / (2 * math.pi)) * 32768) % 32768
            deg = math.degrees(st["angle_rad"])
            msg = f"OK axis={ax} state={3 if st['running'] else 1} init_stage=0 vbus=12.120 ia={st['iq']:.4f} ib=0.0000 en={int(st['running'])} nrst=1 nflt=0 enc_st=0 mag=0 enc_raw={raw} enc_deg={deg:.2f} key=0"
            self._emit("log", f"RX << {msg}")
            self._emit("diag", msg)
        elif op == "param" and len(parts) >= 3:
            sub, ax = parts[1], int(parts[2])
            st = self._sim_axes[ax]
            if sub == "show":
                p = st["params"]
                omega = 2.0 * math.pi * 400.0
                kp = omega * p["ld_h"]
                ki = omega * (p["phase_resistance_ohm"] + 0.08)
                lines = [
                    f"OK axis={ax} saved=1 dirty=0 result=0 running={int(st['running'])} tuning_saved=1 tuning_result=0",
                    f"phase_resistance_ohm={p['phase_resistance_ohm']:.6g}",
                    f"ld_h={p['ld_h']:.6g}",
                    f"lq_h={p['lq_h']:.6g}",
                    f"flux_linkage_wb={p['flux_linkage_wb']:.6g}",
                    f"pole_pairs={int(p['pole_pairs'])}",
                    f"current_limit_a={p['current_limit_a']:.6g}",
                    f"speed_kp={p['speed_kp']:.6g}",
                    f"speed_ki={p['speed_ki']:.6g}",
                    f"calibrated={int(st['cal'])}",
                    "encoder_direction=1",
                    "electrical_zero_rad=1.2345",
                    f"cogging_gain={p['cogging_gain']:.6g}",
                    "cogging_valid=1",
                    "cogging_points=256",
                    "cogging_scale_a=0.001",
                    f"kp_d={kp:.6g}",
                    f"ki_d={ki:.6g}",
                    f"kp_q={kp:.6g}",
                    f"ki_q={ki:.6g}",
                    "END",
                ]
                self._emit("param_dump", lines)
            elif sub == "set" and len(parts) == 5:
                st["params"][parts[3]] = float(parts[4])
                self._emit("reply", "OK STAGED")
            elif sub in ("save", "reload"):
                self._emit("reply", "OK")
        elif op == "tune" and len(parts) == 5:
            ax = int(parts[1])
            st = self._sim_axes[ax]
            st["params"]["speed_kp"] = float(parts[2])
            st["params"]["speed_ki"] = float(parts[3])
            st["params"]["cogging_gain"] = float(parts[4])
            self._emit("reply", "OK")
        elif op == "joint" and len(parts) >= 3:
            sub, ax = parts[1], int(parts[2])
            j = self._sim_axes[ax]["joint"]
            if sub == "show":
                msg = f"OK axis={ax} gear_ratio={j['gear_ratio']:.6g} pos_kp={j['pos_kp']:.6g} max_vel_rad_s={j['max_vel_rad_s']:.6g}"
                self._emit("joint", msg)
            elif sub == "set" and len(parts) == 5:
                j[parts[3]] = float(parts[4])
                self._emit("reply", "OK")
            elif sub == "save":
                self._emit("reply", "OK")
        elif op == "can" and len(parts) >= 2:
            if parts[1] == "show":
                self._emit("can", f"OK id={self._sim_can['id']} timeout_ms={self._sim_can['timeout_ms']}")
            elif parts[1] == "set" and len(parts) == 4:
                k = "timeout_ms" if parts[2] == "timeout" else "id"
                self._sim_can[k] = int(parts[3])
                self._emit("reply", "OK")
            elif parts[1] == "save":
                self._emit("reply", "OK")
        elif op == "calibrate" and len(parts) == 2:
            ax = int(parts[1])
            self._emit("progress", "P CALIBRATION ZERO")
            self._sim_axes[ax]["cal"] = True
            self._emit("reply", "OK CALIBRATED_FULL (演示)")
        elif op == "cogging" and len(parts) == 3:
            self._emit("progress", "P CALIBRATION COGGING")
            self._emit("reply", "OK COGGING_CALIBRATED (演示)")

    def _demo_loop(self) -> None:
        dt = 0.02
        while not self._stop_evt.is_set():
            self._sim_t += dt
            for i, st in enumerate(self._sim_axes):
                if st["running"]:
                    if st["mode"] == 1:  # speed
                        err = st["target_rpm"] - st["rpm"]
                        st["rpm"] += err * 0.14
                        st["iq_ref"] = max(-0.9, min(0.9, err * 0.004 + 0.05 * math.sin(self._sim_t * 3 + i)))
                    elif st["mode"] == 2:  # position
                        perr = st["target_pos"] - st["pos_rad"]
                        st["target_rpm"] = max(-600, min(600, perr * 90.0))
                        st["rpm"] += (st["target_rpm"] - st["rpm"]) * 0.16
                        st["iq_ref"] = max(-0.9, min(0.9, (st["target_rpm"] - st["rpm"]) * 0.005))
                    else:  # current
                        st["rpm"] += (st["iq_ref"] * 1200.0 - st["rpm"]) * 0.05
                    st["iq"] += (st["iq_ref"] - st["iq"]) * 0.4
                    st["pos_rad"] += (st["rpm"] * 2 * math.pi / 60.0) * dt
                    st["angle_rad"] = (st["angle_rad"] + (st["rpm"] * 2 * math.pi / 60.0) * dt) % (2 * math.pi)
                else:
                    st["rpm"] *= 0.9
                    st["iq"] *= 0.8
                vbus = 12.1 + 0.05 * math.sin(self._sim_t * 2.0)
                if self.usb_mode == "host":
                    self._emit(
                        "telemetry",
                        AxisTelemetry(
                            axis=i,
                            running=st["running"],
                            calibrated=st["cal"],
                            faults=0,
                            rpm=st["rpm"],
                            target_rpm=st["target_rpm"],
                            mech_deg=math.degrees(st["angle_rad"]),
                            vbus=vbus,
                            id_a=st["id"],
                            iq_a=st["iq"],
                            control_mode=st["mode"],
                            joint_pos=st["pos_rad"],
                            joint_vel=st["rpm"] * 2 * math.pi / 60.0,
                            iq_ref=st["iq_ref"],
                            pos_valid=True,
                        ),
                    )
                elif self.usb_mode == "vofa" and i == self.vofa_axis:
                    theta_e = st["angle_rad"] * 7.0
                    ia = st["iq"] * math.cos(theta_e)
                    ib = st["iq"] * math.cos(theta_e - 2.0943951)
                    ic = -ia - ib
                    vals = [
                        ia, ib, ic,
                        st["rpm"], vbus,
                        st["id"], st["iq"],
                        0.0, st["iq"] * 10.6,
                        st["pos_rad"] if st["mode"] == 2 else 0.0,
                        st["target_pos"] if st["mode"] == 2 else math.degrees(st["angle_rad"]),
                        float(i),
                        float(self._sim_axes[0]["running"]),
                        float(self._sim_axes[1]["running"]),
                    ]
                    self._emit("vofa", VofaFrame(channels=vals))
            time.sleep(dt)

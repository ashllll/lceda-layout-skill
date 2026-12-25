"""FOC_LL bilateral electronic-shaft demo: twist M0 (limp master) -> M1 follows in position mode.

Usage: python follow_demo.py [--reverse] [--stop-flag PATH]
"""
import math
import os
import queue
import signal
import sys
import time

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from foc_protocol import FocLink, decode_faults

sign = -1.0 if "--reverse" in sys.argv else 1.0
stop_flag = None
if "--stop-flag" in sys.argv:
    i = sys.argv.index("--stop-flag")
    if i + 1 < len(sys.argv):
        stop_flag = sys.argv[i + 1]
        if os.path.exists(stop_flag):
            os.remove(stop_flag)

running = True
def _stop(sig, frm):
    global running
    running = False

signal.signal(signal.SIGINT, _stop)
signal.signal(signal.SIGTERM, _stop)

link = FocLink()
ok, msg = link.connect()
if not ok:
    print("CONNECT FAIL:", msg, flush=True)
    sys.exit(1)

def flush():
    while True:
        try:
            link.events.get_nowait()
        except queue.Empty:
            break

def send_ack(cmd, timeout=0.4):
    link.send_cmd(cmd)
    t_end = time.time() + timeout
    while time.time() < t_end:
        try:
            k, p = link.events.get(timeout=0.02)
        except queue.Empty:
            continue
        if k == "diag":
            return p
        if k == "log" and (p.startswith("RX << OK") or p.startswith("RX << ERR")):
            return p
    return "TIMEOUT"

latest = {0: None, 1: None}
try:
    time.sleep(0.2)
    flush()
    print("STOP M0:", send_ack("stop 0"), flush=True)
    print("STOP M1:", send_ack("stop 1"), flush=True)
    print("ZERO M0:", send_ack("zero 0"), flush=True)
    print("ZERO M1:", send_ack("zero 1"), flush=True)
    print("EN   M1:", send_ack("enable 1 1"), flush=True)
    print("POS0 M1:", send_ack("position 1 0.0"), flush=True)
    print(f"FOLLOW LIVE (sign={sign:+.0f}): twist M0 -> M1 follows! Ctrl+C to stop.", flush=True)

    last_sent = 0.0
    last_tx = 0.0
    last_print = 0.0
    waiting_ack = False
    ack_deadline = 0.0
    t0 = time.time()

    while running and (stop_flag is None or not os.path.exists(stop_flag)):
        try:
            k, p = link.events.get(timeout=0.02)
        except queue.Empty:
            k = None
        if k == "telemetry":
            latest[p.axis] = p
            if p.axis == 1 and p.faults != 0:
                print(f"ABORT: M1 FAULT 0x{p.faults:X} ({decode_faults(p.faults)})", flush=True)
                break
            if not math.isnan(p.vbus) and (p.vbus < 8.5 or p.vbus > 17.0):
                print(f"ABORT: VBUS {p.vbus:.3f}V out of safe range", flush=True)
                break
        elif k == "log" and (p.startswith("RX << OK") or p.startswith("RX << ERR")):
            waiting_ack = False

        now = time.time()
        if waiting_ack and now > ack_deadline:
            waiting_ack = False

        m0, m1 = latest[0], latest[1]
        if m0 is not None and m0.pos_valid and math.isfinite(m0.joint_pos):
            tgt = sign * m0.joint_pos
            if math.isfinite(tgt) and not waiting_ack and (now - last_tx >= 0.025) and abs(tgt - last_sent) >= 0.005:
                link.send_cmd(f"position 1 {tgt:.4f}")
                last_sent = tgt
                last_tx = now
                waiting_ack = True
                ack_deadline = now + 0.12

        if m0 is not None and m1 is not None and now - last_print >= 1.0:
            last_print = now
            if not math.isnan(m0.joint_pos) and not math.isnan(m1.joint_pos):
                print(
                    f"  t={now-t0:5.1f}s  M0={math.degrees(m0.joint_pos):+7.1f}°  M1={math.degrees(m1.joint_pos):+7.1f}°  vbus={m1.vbus:.2f}V",
                    flush=True,
                )
finally:
    flush()
    print("FINAL STOP:", send_ack("stop 0"), "|", send_ack("stop 1"), flush=True)
    link.disconnect()

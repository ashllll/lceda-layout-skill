"""FOC_LL bilateral haptic virtual-shaft demo (spring + damper coupling between M0 & M1).

Twist M0 -> M1 follows AND M0 feels real restoring torque; pinch M1 -> M0 immediately feels resistance!
Usage: python haptic_shaft.py [--k 0.35] [--b 0.006] [--imax 0.45] [--stop-flag PATH]
"""
import math
import os
import queue
import signal
import sys
import time

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from foc_protocol import FocLink, decode_faults

def get_arg(flag, default):
    if flag in sys.argv:
        i = sys.argv.index(flag)
        if i + 1 < len(sys.argv):
            return type(default)(sys.argv[i + 1])
    return default

K = get_arg("--k", 0.35)       # A / rad
B = get_arg("--b", 0.006)      # A / (rad/s)
IMAX = get_arg("--imax", 0.45) # A
stop_flag = get_arg("--stop-flag", "")
if stop_flag and os.path.exists(stop_flag):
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

def clamp(x, lim):
    return max(-lim, min(lim, x))

latest = {0: None, 1: None}
try:
    time.sleep(0.2)
    flush()
    print("ZERO:", send_ack("zero 0"), "|", send_ack("zero 1"), flush=True)
    print("EN  :", send_ack("enable 0 1"), "|", send_ack("enable 1 1"), flush=True)
    print("IQ0 :", send_ack("iq 0 0"), "|", send_ack("iq 1 0"), flush=True)
    print(f"HAPTIC SHAFT LIVE (K={K} A/rad, B={B} A/(rad/s), Imax={IMAX} A)!", flush=True)

    t0 = time.time()
    next_ax = 0
    waiting_ack = False
    ack_deadline = 0.0
    last_print = 0.0
    last_iq = {0: 0.0, 1: 0.0}

    while running and (not stop_flag or not os.path.exists(stop_flag)):
        try:
            k, p = link.events.get(timeout=0.015)
        except queue.Empty:
            k = None
        if k == "telemetry":
            latest[p.axis] = p
            if p.faults != 0:
                print(f"ABORT: M{p.axis} FAULT 0x{p.faults:X} ({decode_faults(p.faults)})", flush=True)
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
        if (
            not waiting_ack
            and m0 is not None
            and m1 is not None
            and m0.pos_valid
            and m1.pos_valid
            and not math.isnan(m0.joint_pos)
            and not math.isnan(m1.joint_pos)
        ):
            err = m1.joint_pos - m0.joint_pos
            w0 = 0.0 if math.isnan(m0.rpm) else m0.rpm * (math.pi / 30.0)
            w1 = 0.0 if math.isnan(m1.rpm) else m1.rpm * (math.pi / 30.0)
            tau = clamp(K * err + B * (w1 - w0), IMAX)
            # Deadband near zero so idle rotors stay completely quiet
            if abs(tau) < 0.008 and abs(err) < 0.015:
                tau = 0.0
            iq_cmd = tau if next_ax == 0 else -tau
            if abs(iq_cmd - last_iq[next_ax]) >= 0.003 or (iq_cmd == 0.0 and last_iq[next_ax] != 0.0):
                link.send_cmd(f"iq {next_ax} {iq_cmd:.4f}")
                last_iq[next_ax] = iq_cmd
                waiting_ack = True
                ack_deadline = now + 0.08
            next_ax ^= 1

        if m0 is not None and m1 is not None and now - last_print >= 1.5:
            last_print = now
            if not math.isnan(m0.joint_pos) and not math.isnan(m1.joint_pos):
                print(
                    f"  t={now-t0:5.1f}s  M0={math.degrees(m0.joint_pos):+7.1f}° ({last_iq[0]:+.3f}A)  M1={math.degrees(m1.joint_pos):+7.1f}° ({last_iq[1]:+.3f}A)  diff={math.degrees(m1.joint_pos-m0.joint_pos):+5.1f}°  vbus={m0.vbus:.2f}V",
                    flush=True,
                )
finally:
    flush()
    print("FINAL STOP:", send_ack("stop 0"), "|", send_ack("stop 1"), flush=True)
    link.disconnect()

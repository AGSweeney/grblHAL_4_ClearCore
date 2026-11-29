"""Bench test of the lathe build's C axis: the spindle motor (M-2) as a rotary axis while stopped.

  caxis_test.py COM3 --i-have-checked-the-bench [--rpm 600]

Turns the spindle motor (M-2) and moves Z (M-1): only with nothing attached to the motors and an
E-stop in reach. Checks:
  - after the spindle stops, C reads the spindle's angle from the index (0..360), one step at most off
  - C moves turn the same angle: the phase follows C, a 360 degree move returns it exactly, and the
    phase epoch does not change
  - mode round trip: a G33 pass starts at the same spindle angle before and after C moves
  - after the spindle has run again, C is back within one turn and still equals the angle
  - a C move while the spindle is on is refused with alarm 17, counted in $CCSTAT
  - spindle load (HLFB measured torque) is reported in |SP: and $CCSTAT ("?" without a PWM signal)
$113/$123 (C rate and acceleration) are raised for the test if lower, then restored. Python 3, pyserial.
"""
import argparse
import re
import sys
import threading
import time

import serial

ap = argparse.ArgumentParser()
ap.add_argument("port")
ap.add_argument("--rpm", type=float, default=600.0)
ap.add_argument("--sync-rpm", type=float, default=60.0,
                help="rpm of the G33 passes compared across the C moves: the start phase is read per sample, "
                     "so its resolution is one sample's spindle steps (0.16 at 60 rpm and 800 step/rev)")
ap.add_argument("--i-have-checked-the-bench", dest="checked", action="store_true")
a = ap.parse_args()
if not a.checked:
    sys.exit("Turns M-2 and moves Z: check that nothing is attached, then add --i-have-checked-the-bench")

s = serial.Serial(a.port, 115200, timeout=0.02)
time.sleep(0.5)
s.read(100000)
lock = threading.Lock()
wlock = threading.Lock()
replies = []
last_status = [""]
failures = []


def reader():
    buf = ""
    while True:
        buf += s.read(4096).decode(errors="replace")
        while "\n" in buf:
            line, buf = buf.split("\n", 1)
            line = line.strip()
            if line.startswith("<"):
                last_status[0] = line
            elif line:
                with lock:
                    replies.append(line)


threading.Thread(target=reader, daemon=True).start()


def send(c, tmo=60.0):
    with lock:
        replies.clear()
    t0 = time.time()
    with wlock:
        s.write((c + "\n").encode())
    while time.time() - t0 < tmo:
        with lock:
            for i, line in enumerate(replies):
                if line == "ok" or line.startswith("error:"):
                    out = "\n".join(replies[:i + 1])
                    del replies[:i + 1]
                    return out
        time.sleep(0.005)
    return "TIMEOUT"


def status():
    last_status[0] = ""
    with wlock:
        s.write(b"?")
    t0 = time.time()
    while not last_status[0] and time.time() - t0 < 1.0:
        time.sleep(0.005)
    return last_status[0]


def wait_idle(tmo=30.0):
    t0 = time.time()
    while time.time() - t0 < tmo:
        st = status()
        if st.startswith("<Idle"):
            return st
        time.sleep(0.05)
    return status()


def setting(n):
    m = re.search(rf"\${n}=([-\d.]+)", send(f"${n}"))
    return float(m[1]) if m else None


def ccstat():
    o = send("$CCSTAT", 3)
    g = lambda p, f=float: f(re.search(p, o)[1]) if re.search(p, o) else None
    return {"rpm": g(r"SP rpm=([-\d.]+)"), "phase": g(r"phase=([-\d.]+)"), "epoch": g(r"epoch=(\d+)", int),
            "first": g(r"first=([-\d.]+)"), "starts": g(r"\|SYNC=(\d+)", int), "load": g(r"\|LOAD=([^|\]]+)", str),
            "refused": g(r"\|C refused=(\d+)", int)}


def c_pos():
    m = re.search(r"MPos:([-\d.]+),([-\d.]+),([-\d.]+),([-\d.]+)", wait_idle())
    return float(m[4]) if m else None


def stopped_idle():
    """Waits for Idle with the spindle at rest, and for the driver to set C from the angle."""
    t0 = time.time()
    while time.time() - t0 < 30:
        if wait_idle().startswith("<Idle") and (ccstat()["rpm"] or 0) == 0:
            break
        time.sleep(0.1)
    time.sleep(0.3)


def check(cond, text):
    print(("  ok    " if cond else "  FAIL  ") + text)
    if not cond:
        failures.append(text)


spr = setting(458)
if not spr or setting(103) is None:
    sys.exit("No $458 or $103: not the 4-axis lathe build?")
step_deg = 360.0 / spr
c_scale = setting(103)
check(abs(c_scale - spr / 360.0) < 1e-3, f"$103 = {c_scale} follows $458/360 = {spr / 360.0:.5f}")
inv = int(setting(3) or 0) & 8 != 0
saved = {n: setting(n) for n in (113, 123, 340)}
if saved[113] < 36000:
    send("$113=36000")  # 100 rpm
if saved[123] < 3600:
    send("$123=3600")   # 10 rev/s^2
if (saved[340] or 0) == 0:
    send("$340=5")


def phase_of_c(c):
    p = (c / step_deg) % spr
    return (spr - p) % spr if inv else p


def check_c_matches(text):
    c, ph = c_pos(), ccstat()["phase"]
    d = (phase_of_c(c) - ph + spr / 2) % spr - spr / 2
    check(abs(d) <= 1.0, f"{text}: C {c:.3f} deg = phase {ph:.2f} steps (off by {d:+.2f} steps)")
    return c, ph


def g33_first():
    n0 = ccstat()["starts"]
    send(f"M3 S{a.sync_rpm:.0f}")
    send("G33 Z-2 K0.5")
    send("G0 Z0")
    send("M5")
    stopped_idle()
    st = ccstat()
    check(st["starts"] == n0 + 1, "the G33 pass started on the index")
    return st["first"]


send("G21 G18 G90 G94 G0 Z0")
print(f"$458={spr} step/rev, {step_deg:.4f} deg/step, C direction {'inverted' if inv else 'normal'}")

print("Spindle run, then C from the angle:")
send("M3 S300")
time.sleep(1.3)
send("M5")
stopped_idle()
c0, ph0 = check_c_matches("after the spindle stopped")
check(0.0 <= c0 < 360.0, f"C within one turn ({c0:.3f})")
epoch = ccstat()["epoch"]

print("G33 before the C moves:")
f0 = g33_first()
check_c_matches("after the pass")

print("C moves:")
for target in (90.0, -45.0, 180.0):
    send(f"G0 C{target}")
    check_c_matches(f"G0 C{target:g}")
c1, ph1 = c_pos(), ccstat()["phase"]
send("G91 G0 C360")
send("G90")
c2, ph2 = c_pos(), ccstat()["phase"]
check(abs(ph2 - ph1) < 1e-6 and abs(c2 - c1 - 360.0) < 1e-3, f"360 deg: phase {ph1:.4f} -> {ph2:.4f}, C {c1:.3f} -> {c2:.3f}")
check(ccstat()["epoch"] == epoch, f"phase epoch unchanged ({epoch})")

print("G33 after the C moves (mode round trip):")
f1 = g33_first()
res = a.sync_rpm / 60.0 * spr / 5000.0  # Spindle steps per sample: the resolution of the reading.
check(abs(f1 - f0) <= res + 0.01, f"first Z step at spindle phase {f0:.2f} before, {f1:.2f} after (resolution {res:.2f})")
c3, _ = check_c_matches("after the spindle ran again")
check(0.0 <= c3 < 360.0, f"C back within one turn ({c3:.3f})")
check(ccstat()["epoch"] == epoch, "phase epoch unchanged")

print("C move with the spindle on:")
r0 = ccstat()["refused"]
send(f"M3 S{a.rpm:.0f}")
send("G0 C10")
time.sleep(0.5)
alarm = status()
check(alarm.startswith("<Alarm"), f"refused: {alarm.split('|')[0]}>")
check(ccstat()["refused"] == r0 + 1, "counted in $CCSTAT")
with wlock:
    s.write(b"\x18")
time.sleep(1.5)
send("$X")
stopped_idle()
check(ccstat()["epoch"] == epoch, "phase epoch unchanged after the reset")
check_c_matches("after the reset")

print("Spindle load:")
send(f"M3 S{a.rpm:.0f}")
time.sleep(1.0)
sp = re.search(r"\|SP:[^|>]*", status())
load = ccstat()["load"]
print(f"  status {sp[0] if sp else '(no SP field)'}, $CCSTAT LOAD={load}"
      + ("  (no HLFB PWM: set M-2's HLFB to a measured torque mode in MSP)" if load == "?" else " % of peak torque"))
check(sp is not None and re.fullmatch(r"\|SP:-?\d+,-?\d+,\d+,(\?|-?\d+)", sp[0]) is not None, "|SP: has the load as an integer or ?")
send("M5")
stopped_idle()

for n, v in saved.items():
    if v is not None and setting(n) != v:
        send(f"${n}={v:g}")
print("PASS" if not failures else f"FAIL ({len(failures)})")
sys.exit(1 if failures else 0)

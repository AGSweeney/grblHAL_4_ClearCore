"""Bench test of spindle synchronized motion in the lathe build (synthetic encoder, spindle_servo.c).

  spindle_sync_test.py COM3 --i-have-checked-the-bench [--rpm 600] [--pitch 1.5] [--passes 5] [--length 20]

Turns the spindle motor (M-2) and moves Z (M-1) and X (M-0): only with nothing attached to the motors
and an E-stop in reach. Z travels from Z0 to -length and back. Checks:
  - G95: feed per revolution gives the expected move time
  - G33: each pass starts on the index (counted by the driver, no timeouts), the commanded spindle
    angle at the first Z step is the same on every pass (within the spindle steps of one sample), the
    pitch while cruising equals K (from the |SP: status field: Z steps against spindle steps), and Z
    ends exactly on its target
  - G76: runs its passes, each started on the index
Needs $458 (spindle steps/rev) and $102 (Z steps/mm) to match the motors. Python 3 with pyserial.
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
ap.add_argument("--pitch", type=float, default=1.5)
ap.add_argument("--passes", type=int, default=5)
ap.add_argument("--length", type=float, default=20.0)
ap.add_argument("--runin-accel", type=float, default=50.0, help="Z acceleration (mm/s^2) for the run-in check, 0 to skip; $122 is restored")
ap.add_argument("--no-taper", dest="taper", action="store_false", help="skip the taper G33 (moves X from 10 to 20)")
ap.add_argument("--i-have-checked-the-bench", dest="checked", action="store_true")
a = ap.parse_args()
if not a.checked:
    sys.exit("Turns M-2 and moves X and Z: check that nothing is attached, then add --i-have-checked-the-bench")

s = serial.Serial(a.port, 115200, timeout=0.02)
time.sleep(0.5)
s.read(100000)
lock = threading.Lock()
wlock = threading.Lock()  # Windows serial: one writer at a time.
replies = []      # Lines other than status reports.
status_log = []   # (time, state, z steps, spindle steps) from |SP:, while logging is on.
logging_on = threading.Event()
failures = []
SP = re.compile(r"\|SP:(-?\d+),(-?\d+),(\d+)")


def reader():
    buf = ""
    while True:
        buf += s.read(4096).decode(errors="replace")
        while "\n" in buf:
            line, buf = buf.split("\n", 1)
            line = line.strip()
            if line.startswith("<"):
                m = SP.search(line)
                if m and logging_on.is_set():
                    with lock:
                        status_log.append((time.time(), line[1:].split("|")[0], int(m[1]), int(m[2])))
            elif line:
                with lock:
                    replies.append(line)


threading.Thread(target=reader, daemon=True).start()


def send(c, tmo=60.0):
    """Sends a line, returns (seconds, reply lines up to ok/error)."""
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
                    return time.time() - t0, out
        time.sleep(0.005)
    return time.time() - t0, "TIMEOUT"


def poll_status(stop):
    while not stop.is_set():
        with wlock:
            s.write(b"?")
        time.sleep(0.04)


def setting(n):
    _, o = send(f"${n}")
    m = re.search(rf"\${n}=([-\d.]+)", o)
    return float(m[1]) if m else None


def ccstat():
    _, o = send("$CCSTAT", 3)
    m = re.search(r"\|SYNC=(\d+),timeouts=(\d+),first=([-\d.]+)", o)
    e = re.search(r"epoch=(\d+)", o)
    return (int(m[1]), int(m[2]), float(m[3]), int(e[1])) if m and e else None


def check(cond, text):
    print(("  ok    " if cond else "  FAIL  ") + text)
    if not cond:
        failures.append(text)


spr, zmm = setting(458), setting(102)
if not spr or not zmm:
    sys.exit("No $458 or $102: not the lathe build?")
if (setting(340) or 0) == 0:
    send("$340=5")
steps_sample = a.rpm / 60.0 * spr / 5000.0
print(f"$458={spr} step/rev, $102={zmm} step/mm, {a.rpm:.0f} rpm ({steps_sample:.2f} spindle steps per sample)")

send("G21 G18 G90 G94 G0 X0 Z0")  # G18: G76 needs the ZX plane.
send("G4 P0")  # Motion lines reply ok when queued: wait for the move.
dt, o = send(f"M3 S{a.rpm:.0f}")
check("ok" in o, f"M3 S{a.rpm:.0f} ({dt:.2f} s)")
time.sleep(0.3)
c0 = ccstat()

# G95: 2 mm at 0.1 mm/rev. The ok comes when the move is queued: G4 P0 waits for it.
t0 = time.time()
send("G95 G1 Z-2 F0.1")
_, o = send("G4 P0")
dt = time.time() - t0
expect = 2.0 / (0.1 * a.rpm) * 60.0
check("ok" in o and abs(dt - expect) / expect < 0.08, f"G95 G1 Z-2 F0.1 took {dt:.2f} s, expected about {expect:.2f} s")
send("G94 G0 Z0")
send("G4 P0")

# G33 passes.
firsts, pitches = [], []
z_end = round(-a.length * zmm)
for p in range(a.passes):
    send("G0 Z0")
    send("G4 P0")
    with lock:
        status_log.clear()
    logging_on.set()
    stop = threading.Event()
    th = threading.Thread(target=poll_status, args=(stop,), daemon=True)
    th.start()
    dt, o = send(f"G33 Z{-a.length:.3f} K{a.pitch:.4f}")
    stop.set()
    th.join()
    s.write(b"?")
    time.sleep(0.15)
    logging_on.clear()
    if "ok" not in o:
        check(False, f"pass {p + 1}: G33 replied {o.strip()!r}")
        break
    c = ccstat()
    firsts.append(c[2])
    with lock:
        log = list(status_log)
    # Pitch from the middle half of the travel: least squares of Z steps against spindle steps.
    mid = [(z, sp) for (_, _, z, sp) in log if 0.25 * z_end >= z >= 0.75 * z_end]
    pitch = float("nan")
    if len(mid) >= 4:
        n = len(mid)
        mz = sum(z for z, _ in mid) / n
        ms = sum(sp for _, sp in mid) / n
        slope = sum((sp - ms) * (z - mz) for z, sp in mid) / sum((sp - ms) ** 2 for _, sp in mid)
        pitch = abs(slope) * spr / zmm
        pitches.append(pitch)
    z_now = log[-1][2] if log else None
    print(f"  pass {p + 1}: {dt:.2f} s, first Z step at spindle phase {c[2]:.2f} steps, "
          f"pitch {pitch:.5f} mm/rev ({len(mid)} samples), Z={z_now}")
    check(z_now == z_end, f"pass {p + 1}: Z ended at {z_now} steps, target {z_end}")

c1 = ccstat()
check(c1[0] - c0[0] == a.passes, f"{c1[0] - c0[0]} synchronized starts on the index for {a.passes} passes")
check(c1[1] == c0[1], f"index wait timeouts: {c1[1] - c0[1]}")
if firsts:
    spread = max(firsts) - min(firsts)
    check(spread <= steps_sample + 1.0, f"first Z step phase spread {spread:.2f} steps over {len(firsts)} passes "
          f"(allowed {steps_sample + 1.0:.2f}: one sample + 1)")
if pitches:
    worst = max(abs(x - a.pitch) for x in pitches)
    check(worst / a.pitch < 0.002, f"cruise pitch within {worst:.5f} mm/rev of K{a.pitch} (0.2% allowed: status sampling)")
check(c1[3] == c0[3], f"phase epoch unchanged ({c1[3]})")

# G76: external thread, a few passes.
send("G0 X10 Z2")
send("G4 P0")
c2 = ccstat()
dt, o = send(f"G76 P{a.pitch:.4f} Z{-a.length / 2:.3f} I-1 J0.3 K0.9 Q29.5 H1", tmo=180)
c3 = ccstat()
check("ok" in o, f"G76 replied {o.strip().splitlines()[-1] if o.strip() else o!r} after {dt:.1f} s")
check(c3[0] - c2[0] >= 3 and c3[1] == c2[1], f"G76: {c3[0] - c2[0]} passes started on the index, {c3[1] - c2[1]} timeouts")


def logged(cmd, tmo=120.0):
    """Runs a synchronized move with the |SP: status logged. Returns (seconds, reply, log)."""
    with lock:
        status_log.clear()
    logging_on.set()
    stop = threading.Event()
    th = threading.Thread(target=poll_status, args=(stop,), daemon=True)
    th.start()
    dt, o = send(cmd, tmo)
    stop.set()
    th.join()
    with wlock:
        s.write(b"?")
    time.sleep(0.15)
    logging_on.clear()
    with lock:
        return dt, o, list(status_log)


def fit(points):
    """Least squares y = m x + b."""
    n = len(points)
    mx = sum(x for x, _ in points) / n
    my = sum(y for _, y in points) / n
    m = sum((x - mx) * (y - my) for x, y in points) / sum((x - mx) ** 2 for x, _ in points)
    return m, my - m * mx


# Run-in: with a low Z acceleration the start is long enough to see in the status samples. Z starts on
# the index from rest while the spindle turns at speed, so once Z cruises it lags the ideal thread line
# (through the index) by the acceleration distance v^2 / (2 a). The lag is the same on every pass.
if a.runin_accel > 0:
    accel0 = setting(122)
    send(f"$122={a.runin_accel:g}")
    send("G0 X0 Z0")
    send("G4 P0")
    v = a.pitch * a.rpm / 60.0
    theory = v * v / (2.0 * a.runin_accel)
    lags = []
    for p in range(2):
        send("G0 Z0")
        send("G4 P0")
        dt, o, log = logged(f"G33 Z{-a.length:.3f} K{a.pitch:.4f}")
        moving = [(sp, -z) for (_, _, z, sp) in log if z != 0]
        if "ok" not in o or len(moving) < 8:
            check(False, f"run-in pass {p + 1}: {o.strip()!r}, {len(moving)} samples")
            continue
        s_index = spr * int((moving[0][0] - 1) // spr)  # The index at or before the first Z step.
        cruise = [(sp, z) for sp, z in moving if 0.3 * a.length * zmm <= z <= 0.8 * a.length * zmm]
        m, b = fit(cruise)
        lag = (m * s_index + b) / zmm * -1.0  # Ideal minus actual Z, mm, at any spindle position in cruise.
        lags.append(lag)
        print(f"  run-in pass {p + 1}: cruise pitch {m * spr / zmm:.5f} mm/rev, Z lags the index line by {lag:.3f} mm "
              f"(theory v^2/2a = {theory:.3f} mm at {v:.1f} mm/s, {a.runin_accel:g} mm/s^2)")
    send(f"$122={accel0:g}")
    if lags:
        check(abs(lags[0] - theory) < 0.1 * theory + 0.02, f"run-in lag {lags[0]:.3f} mm matches v^2/2a = {theory:.3f} mm")
    if len(lags) == 2:
        check(abs(lags[0] - lags[1]) < 0.01, f"run-in lag repeats: {lags[0]:.3f} / {lags[1]:.3f} mm")

# Taper: G33 with X moving too. Does K apply along Z or along the path? Reported, not judged.
if a.taper:
    send("G7 G0 X10 Z0")  # G7: X as a diameter.
    send("G4 P0")
    dt, o, log = logged(f"G33 X20 Z{-a.length:.3f} K{a.pitch:.4f}")
    mid = [(sp, -z) for (_, _, z, sp) in log if 0.25 * a.length * zmm <= -z <= 0.75 * a.length * zmm]
    if "ok" in o and len(mid) >= 4:
        m, _ = fit(mid)
        zpitch = m * spr / zmm
        radial = 5.0  # X10 to X20 on the diameter.
        along_path = a.pitch * a.length / (a.length ** 2 + radial ** 2) ** 0.5
        print(f"  taper X10->X20 over Z-{a.length:g}: Z advances {zpitch:.5f} mm/rev; "
              f"K along Z would give {a.pitch:.5f}, K along the path {along_path:.5f}")
        check(True, f"taper G33 ran ({'K along Z' if abs(zpitch - a.pitch) < abs(zpitch - along_path) else 'K along the path'})")
    else:
        check(False, f"taper G33: {o.strip()!r}, {len(mid)} samples")

send("G0 X0 Z0")
send("M5")
print("PASS" if not failures else f"FAIL ({len(failures)})")
sys.exit(1 if failures else 0)

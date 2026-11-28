"""Bench test of the lathe build's servo spindle on M-2 (spindle_servo.c).

  spindle_test.py COM3 --i-have-checked-the-bench [--rpm 3000] [--axes]

Turns the M-2 motor, so only with nothing attached to it and an E-stop in reach. Checks, against $458
(steps per revolution), $459 (acceleration) and $340 (at-speed tolerance, set to 5 if it is 0):
  - M3 waits for the speed, and the step rate at speed matches the rpm
  - a speed change ramps at the acceleration
  - M4 reverses through zero, and waits for the new speed
  - M5 ramps down and returns once stopped
  - with --axes: X and Z move back and forth while the spindle runs at --rpm, and return to step 0
  - no missed samples or step overruns; the longest sample interrupt is reported
The E-stop ramp needs a hand on the E-stop: run with --estop and press it when asked.
Settings changed: $340 only if it was 0. Needs Python 3 with pyserial.
"""
import argparse
import re
import sys
import time

import serial

ap = argparse.ArgumentParser()
ap.add_argument("port")
ap.add_argument("--rpm", type=float, default=3000.0)
ap.add_argument("--axes", action="store_true", help="also move X and Z 40 mm and back at F2000")
ap.add_argument("--estop", action="store_true", help="ask for the E-stop to be pressed while at speed")
ap.add_argument("--i-have-checked-the-bench", dest="checked", action="store_true")
a = ap.parse_args()
if not a.checked:
    sys.exit("Turns the motor on M-2: check that nothing is attached, then add --i-have-checked-the-bench")

s = serial.Serial(a.port, 115200, timeout=0.05)
time.sleep(0.5)
s.read(100000)
failures = []
sample_max = 0  # Longest sample interrupt over every $CCSTAT (each call resets the board's maximum).


def send(c, tmo=20.0):
    t0 = time.time()
    s.write((c + "\n").encode())
    out = ""
    while time.time() - t0 < tmo:
        out += s.read(4096).decode(errors="replace")
        if re.search(r"(^|\n)(ok|error:\d+)\r?\n", out):
            break
    return time.time() - t0, out


def setting(n):
    _, o = send(f"${n}")
    m = re.search(rf"\${n}=([-\d.]+)", o)
    return float(m[1]) if m else None


def stat():
    _, o = send("$CCSTAT", 3)
    m = re.search(r"SP rpm=([-\d.]+),target=([-\d.]+),steps=(-?\d+)", o)
    pos = dict(re.findall(r"\|(M\d)=(-?\d+)", o))
    f = {k: int(v) for k, v in re.findall(r"\|(SAMPLE us|MISS|OVR)=(\d+)", o)}
    global sample_max
    sample_max = max(sample_max, f.get("SAMPLE us", 0))
    return (float(m[1]), float(m[2]), int(m[3]), pos, f) if m else None


def status():
    s.write(b"?")
    time.sleep(0.2)
    return s.read(4096).decode(errors="replace")


def check(cond, text):
    print(("  ok    " if cond else "  FAIL  ") + text)
    if not cond:
        failures.append(text)


steps_rev, accel = setting(458), setting(459)
if not steps_rev or not accel:
    sys.exit("No $458/$459: not the lathe build?")
if (setting(340) or 0) == 0:
    send("$340=5")
rpm_s = accel * 60.0
print(f"$458={steps_rev} step/rev, $459={accel} rev/s^2 ({rpm_s:.0f} rpm/s)")
send("M5")
stat()  # Reset the maximums.

# M3: waits for the speed.
low = min(600.0, a.rpm)
dt, o = send(f"M3 S{low:.0f}")
expect = 0.25 + low / rpm_s  # Library enable delay + ramp.
check("ok" in o and abs(dt - expect) < 0.35, f"M3 S{low:.0f} returned after {dt:.2f} s, expected about {expect:.2f} s")
r0 = stat()
t0 = time.time()
time.sleep(1.0)
r1 = stat()
rate = (r1[2] - r0[2]) / (time.time() - t0)
check(abs(rate - low / 60 * steps_rev) / (low / 60 * steps_rev) < 0.03, f"step rate {rate:.0f}/s at {low:.0f} rpm, expected {low / 60 * steps_rev:.0f}/s")

# Speed change: ramps.
send(f"S{a.rpm:.0f}")
samples = []
t0 = time.time()
while time.time() - t0 < a.rpm / rpm_s + 2:
    r = stat()
    samples.append((time.time() - t0, r[0]))
    if r[0] == r[1]:
        break
    time.sleep(0.2)
ramp = [p for p in samples if low + 50 < p[1] < a.rpm - 50]
if len(ramp) >= 2:
    meas = (ramp[-1][1] - ramp[0][1]) / (ramp[-1][0] - ramp[0][0])
    check(abs(meas - rpm_s) / rpm_s < 0.05, f"ramp {meas:.0f} rpm/s, expected {rpm_s:.0f}")
check(samples[-1][1] == a.rpm, f"reached {samples[-1][1]:.1f} rpm")

if a.axes:
    s0 = stat()[3]
    for c in ["G91 G1 X40 Z-40 F2000", "G1 X-40 Z40", "G90"]:
        send(c)
    while "Idle" not in status():
        pass
    time.sleep(0.1)
    r = stat()
    check(r[3].get("M0") == s0.get("M0") and r[3].get("M1") == s0.get("M1"), f"X/Z back at their start step counts ({r[3].get('M0')}, {r[3].get('M1')})")

# M4: through zero, waits.
dt, o = send(f"M4 S{low:.0f}")
expect = (a.rpm + low) / rpm_s
check("ok" in o and abs(dt - expect) < 0.4, f"M4 S{low:.0f} returned after {dt:.2f} s, expected about {expect:.2f} s")
r = stat()
check(r[0] == -low, f"running at {r[0]:.1f} rpm (negative: CCW)")

if a.estop:
    input("Press the E-stop now, then Enter: ")
    time.sleep(low / rpm_s + 0.5)
    r = stat()
    check(r[0] == 0.0, f"spindle at {r[0]:.1f} rpm after the E-stop ramp")
    _, o = send("$CCSTAT", 3)
    check("|M2=" in o and re.search(r"\|M2=-?\d+,-", o) is not None, "M-2 disabled after the ramp")
    input("Release the E-stop, then Enter: ")
    s.write(b"\x18")
    time.sleep(1.0)
    s.read(100000)
    send("$X")

# M5: ramps down, returns once stopped.
dt, o = send("M5")
expect = low / rpm_s if not a.estop else 0.0
check("ok" in o and abs(dt - expect) < 0.35, f"M5 returned after {dt:.2f} s, expected about {expect:.2f} s")
r = stat()
check(r[0] == 0.0, f"stopped ({r[0]:.1f} rpm)")
check(r[4].get("MISS", 0) == 0 and r[4].get("OVR", 0) == 0, f"MISS={r[4].get('MISS')} OVR={r[4].get('OVR')}")
print(f"  info  longest sample interrupt: {sample_max} us of 200 (includes flash writes of settings)")

print("PASS" if not failures else f"FAIL ({len(failures)})")
sys.exit(1 if failures else 0)

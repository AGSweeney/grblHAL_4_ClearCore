"""Smoke test over USB. Commands no motion. Usage: smoke_test.py COM3 [--expect-100 VALUE | --set-100 VALUE]"""
import argparse
import sys
import time

import serial

ap = argparse.ArgumentParser()
ap.add_argument("port")
ap.add_argument("--set-100", type=float, help="write $100 and check it reads back")
ap.add_argument("--expect-100", type=float, help="check $100, e.g. after a power cycle")
a = ap.parse_args()
fails = 0


def check(name, ok, detail=""):
    global fails
    fails += not ok
    print(("PASS " if ok else "FAIL ") + name + (f"  {detail}" if detail else ""))


s = serial.Serial(a.port, 115200, timeout=0.05, write_timeout=2)


def collect(seconds, until=("ok", "error")):
    end, out, buf = time.time() + seconds, [], b""
    while time.time() < end:
        buf += s.read(4096)
        while b"\n" in buf:
            line, buf = buf.split(b"\n", 1)
            line = line.decode(errors="replace").strip()
            if line:
                out.append(line)
                if until and line.startswith(until):
                    return out
    return out


def cmd(text, seconds=3):
    s.write((text + "\n").encode())
    return collect(seconds)


def get100():
    for line in cmd("$$", 5):
        if line.startswith("$100="):
            return float(line[5:])


out = collect(2, until=("GrblHAL",))
check("banner on connect", any("GrblHAL" in x for x in out), str(out[-1:]))
time.sleep(0.3)
s.reset_input_buffer()
s.write(b"\x18")
out = collect(2, until=("GrblHAL",))
check("soft reset banner", any("GrblHAL" in x for x in out), str(out[-2:]))
collect(0.5, until=None)

out = cmd("$I")
check("$I", out[-1:] == ["ok"], " | ".join(x for x in out if x.startswith(("[VER", "[DRIVER", "[BOARD", "[OPT", "[NVS"))))
out = cmd("$$", 5)
check("$$", out[-1:] == ["ok"] and any(x.startswith("$100=") for x in out), f"{len(out)} lines")

s.write(b"?")
out = collect(1, until=("<",))
check("? status", any(x.startswith("<") for x in out), str(out))

n = 0
for _ in range(100):
    s.write(b"?")
    n += any(x.startswith("<") for x in collect(1, until=("<",)))
check("100 status reports", n == 100, str(n))

ok = all(cmd(f"G4P{0.001 * i:.3f}")[-1:] == ["ok"] for i in range(1, 11))
check("10 short dwells", ok)
t = time.time()
out = cmd("G4P1", 5)
dt = time.time() - t
check("1 s dwell timing", out[-1:] == ["ok"] and 0.95 < dt < 1.2, f"{dt:.3f} s")

# Character counting stream: exercises receive flow control, including 64 byte multiples.
lines, sent, acks, inflight, bad = [f"G90G94(line {i:03d} {'x' * (i % 48)})\n".encode() for i in range(500)], 0, 0, [], 0
t = time.time()
while acks < len(lines) and time.time() - t < 30:
    while sent < len(lines) and sum(inflight) + len(lines[sent]) < 1000:
        s.write(lines[sent])
        inflight.append(len(lines[sent]))
        sent += 1
    for x in collect(0.02, until=None):
        if x.startswith(("ok", "error")) and inflight:
            acks += 1
            bad += x != "ok"
            inflight.pop(0)
check("500 line stream", acks == 500 and not bad, f"{acks} acks, {bad} errors, {time.time() - t:.2f} s")

for size in (63, 64, 65, 128, 192, 256):
    out = cmd("(" + "y" * (size - 3) + ")", 2)
    check(f"{size} byte write", out[-1:] == ["ok"], str(out))

# CMD_STOP flushes input from interrupt context while the parser is reading it.
bad = 0
for i in range(200):
    s.write(b"(flush me)\n" * (1 + i % 40) + b"\x19")
    collect(0.03, until=None)
    if i % 10 == 9:
        collect(0.2, until=None)
        bad += cmd("$I")[-1:] != ["ok"]
        cmd("$X")
check("200 stops while streaming", bad == 0, f"{bad} bad")

if a.set_100 is not None:
    out = cmd(f"$100={a.set_100}")
    time.sleep(0.5)
    check("set $100", out[-1:] == ["ok"] and get100() == a.set_100)
if a.expect_100 is not None:
    v = get100()
    check("$100 persisted", v == a.expect_100, str(v))

print("FAILED" if fails else "OK")
sys.exit(1 if fails else 0)

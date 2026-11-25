"""MOVES ALL AXES. Only for a bench with no motors, or uncoupled motors, and E-stop in reach.

Checks that grblHAL's machine position equals the steps the ClearCore library sent,
and reports interrupt load. Usage: motion_test.py COM3 --i-have-checked-the-bench
Changes $1, $100-$102, $110-$112 and $120-$122 and restores them.
"""
import argparse
import random
import re
import sys
import time

import serial

ap = argparse.ArgumentParser()
ap.add_argument("port")
ap.add_argument("--i-have-checked-the-bench", action="store_true", required=True)
ap.add_argument("--seed", type=int, default=1)
ap.add_argument("--with-motors", action="store_true", help="run although a motor reports HLFB")
a = ap.parse_args()
random.seed(a.seed)
SPMM, fails = 200.0, 0
s = serial.Serial(a.port, 115200, timeout=0.02, write_timeout=5)
buf = b""


def lines(seconds):
    global buf
    end = time.time() + seconds
    while time.time() < end:
        buf += s.read(4096)
        while b"\n" in buf:
            l, buf = buf.split(b"\n", 1)
            l = l.decode(errors="replace").strip()
            if l:
                yield l


def check(name, ok, detail=""):
    global fails
    fails += not ok
    print(("PASS " if ok else "FAIL ") + name + (f"  {detail}" if detail else ""), flush=True)


def cmd(text, seconds=10):
    s.write((text + "\n").encode())
    out = []
    for l in lines(seconds):
        out.append(l)
        if l.startswith(("ok", "error")):
            break
    return out


def status():
    s.write(b"?")
    for l in lines(1):
        m = re.match(r"<(\w+(?::\d+)?)\|MPos:([-\d.,]+)", l)
        if m:
            return m[1], [float(x) for x in m[2].split(",")]
    return "none", []


def wait(states=("Idle", "Alarm"), seconds=40):
    end = time.time() + seconds
    while time.time() < end:
        st = status()
        if st[0] in states:
            return st
        time.sleep(0.05)
    return status()


def stat():
    for l in cmd("$CCSTAT"):
        if l.startswith("[CCSTAT"):
            return {
                "us": int(re.search(r"us=(\d+)", l)[1]),
                "ev": int(re.search(r"EV=(\d+)", l)[1]),
                "sample": int(re.search(r"SAMPLE us=(\d+)", l)[1]),
                "ovr": int(re.search(r"OVR=(\d+)", l)[1]),
                "pos": [int(x) for x in re.findall(r"M\d=(-?\d+)", l)],
                "raw": l,
            }


def agree(name):
    time.sleep(0.05)
    st, mpos = wait()
    c = stat()
    want = [round(p * SPMM) for p in mpos]
    check(name, st == "Idle" and c["pos"] == [w + b for w, b in zip(want, base)] and "carry" not in c["raw"],
          f"{st} steps {want} ISR {c['us']} us, {c['ev']} events, {c['ovr']} overruns")
    return c


def stream(g, feed_total=1000, seconds=180):
    sent = acks = 0
    inflight, end = [], time.time() + seconds
    bad = []
    while acks < len(g) and time.time() < end:
        while sent < len(g) and sum(inflight) + len(g[sent]) + 1 < feed_total:
            s.write((g[sent] + "\n").encode())
            inflight.append(len(g[sent]) + 1)
            sent += 1
        for l in lines(0.02):
            if l.startswith(("ok", "error")) and inflight:
                acks += 1
                inflight.pop(0)
                if l != "ok":
                    bad.append(l)
    return acks == len(g) and not bad, bad


time.sleep(0.6)
s.write(b"\x18")
time.sleep(0.8)
s.reset_input_buffer()
cmd("$X")
old = {m[1]: m[2] for m in (re.match(r"\$(\d+)=([-\d.]+)$", l) for l in cmd("$$")) if m}
use = {"1": "255"}
for i in "012":
    use.update({"10" + i: str(SPMM), "11" + i: "60000", "12" + i: "4000"})  # 200 kHz at maximum rate
try:
    for k, v in use.items():
        check(f"set ${k}", cmd(f"${k}={v}")[-1:] == ["ok"])
    cmd("G21G90G94G54")
    cmd("G10L2P1X0Y0Z0")
    st, mpos = wait()
    c = stat()
    base = [p - round(m * SPMM) for p, m in zip(c["pos"], mpos)]
    print("start", c["raw"])
    if ",EH," in c["raw"] and not a.with_motors:
        raise SystemExit("a motor reports HLFB: this test runs at up to 1875 rpm, see --with-motors")

    cmd("G0X10")
    agree("single axis rapid")
    cmd("G1X-10Y5Z-2.5F600")
    agree("three axis line")
    cmd("G1Y5.005F10")
    agree("one step")
    cmd("G2X10Y5.005I10J0F3000")
    agree("arc")

    stat()
    t = time.time()
    cmd("G0X1500Y-1500Z1500", 5)
    c = agree("200 kHz on three axes")
    check("full rate reached without overrun", c["ev"] >= 40 and c["ovr"] == 0)
    check("200 kHz handler time", c["us"] < 120, f"{c['us']} us of 200 us")
    check("200 kHz sample interrupt", c["sample"] < 160, f"{c['sample']} us of 200 us")

    g = [f"G1X{random.uniform(-20, 20):.3f}Y{random.uniform(-20, 20):.3f}Z{random.uniform(-5, 5):.3f}F{random.choice([3000, 6000, 12000, 25000])}" for _ in range(300)]
    ok, bad = stream(["G0X0Y0Z0"] + g)
    check("stream random moves", ok, str(bad[:3]))
    agree("random moves")
    ok, _ = stream([f"G1X{0.005 * (i % 2):.3f}F3000" for i in range(400)])
    agree("400 one step reversals")

    cmd("G1X0Y0Z0F6000")
    wait()
    for i in range(10):
        s.write(b"G1X200F12000\n")
        time.sleep(0.15 + 0.05 * i)
        s.write(b"!")
        wait(("Hold:0", "Idle"))
        time.sleep(0.1)
        s.write(b"~")
        wait()
        cmd("G0X0")
        wait()
    agree("10 feed holds")

    for i in range(5):
        cmd("$J=G91X100F40000")
        time.sleep(0.2 + 0.05 * i)
        s.write(b"\x85")
        wait()
    agree("5 jog cancels")

    # Reset in motion: the core counts a step one tick before it is output, so each abort may
    # drop one step per axis (it reports position lost). Anything more is a driver error.
    off, deltas = [0, 0, 0], []
    for i in range(40):
        s.write(b"G0X0Y0Z0\n" if i % 2 else b"G0X300Y200Z-100\n")
        time.sleep(0.3 + 0.007 * i)
        s.write(b"\x18")
        time.sleep(0.4)
        for _ in lines(0.1):
            pass
        st, mpos = status()
        c = stat()
        now = [p - b - round(m * SPMM) for p, b, m in zip(c["pos"], base, mpos)]
        deltas += [n - o for n, o in zip(now, off)]
        off = now
        cmd("$X")
    check("40 resets in motion, at most one step each", max(map(abs, deltas)) <= 1,
          str({d: deltas.count(d) for d in sorted(set(deltas))}))
    print("end  ", stat()["raw"])
finally:
    s.write(b"\x18")
    time.sleep(0.8)
    for _ in lines(0.2):
        pass
    cmd("$X")
    for k in use:
        if k in old:
            cmd(f"${k}={old[k]}")

print("FAILED" if fails else "OK")
sys.exit(1 if fails else 0)

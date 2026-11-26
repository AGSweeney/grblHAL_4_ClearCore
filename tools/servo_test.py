"""MOVES X AND Y SERVOS. Uncoupled loads only, E-stop in reach.

Stages: resolution check, speed steps, then random lines and arcs with feed holds.
1 unit = 1 motor revolution. Usage:
  servo_test.py COM3 --steps-per-rev 3200 --rpm 1500 --accel 10 --minutes 15 --i-have-checked-the-bench
Stops at the first fault, overrun, step count mismatch or sample interrupt over --isr-limit.
Leaves the settings from --leave (default: the ones used for the test) when it passes.
"""
import argparse, math, random, re, sys, time
import serial

ap = argparse.ArgumentParser()
ap.add_argument("port")
ap.add_argument("--steps-per-rev", type=float, required=True)
ap.add_argument("--rpm", type=float, default=1500)
ap.add_argument("--accel", type=float, default=10, help="rev/s^2")
ap.add_argument("--minutes", type=float, default=15)
ap.add_argument("--isr-limit", type=int, default=160, help="limit on the library's sample interrupt duration, us")
ap.add_argument("--seed", type=int, default=1)
ap.add_argument("--bank-test", action="store_true", help="erase and write the scratch flash block every second ($CCBANK) and fail on any upper bank access from interrupts")
ap.add_argument("--i-have-checked-the-bench", action="store_true", required=True)
a = ap.parse_args()
random.seed(a.seed)
SPR = a.steps_per_rev
s = serial.Serial(a.port, 115200, timeout=0.02, write_timeout=5)
buf, worst_isr, fails = "", 0, 0
log = open("build/servo_test.log", "a", buffering=1)


def out(*x):
    t = time.strftime("%H:%M:%S ") + " ".join(str(i) for i in x)
    print(t, flush=True)
    log.write(t + "\n")


def lines(sec):
    global buf
    end = time.time() + sec
    while time.time() < end:
        buf += s.read(4096).decode(errors="replace")
        while "\n" in buf:
            l, buf = buf.split("\n", 1)
            l = l.strip()
            if l:
                if l.startswith(("ALARM", "[MSG")) or "ALARM:" in l:
                    out("<<", l)
                yield l


def cmd(text, sec=10):
    s.write((text + "\n").encode())
    r = []
    for l in lines(sec):
        r.append(l)
        if l.startswith(("ok", "error")):
            break
    return r


def status():
    s.write(b"?")
    for l in lines(1):
        m = re.match(r"<(\w+(?::\d+)?)\|MPos:([-\d.,]+)", l)
        if m:
            return m[1], [float(x) for x in m[2].split(",")]
    return "none", []


def stat():
    for l in cmd("$CCSTAT"):
        if l.startswith("[CCSTAT"):
            return {"raw": l, "us": int(re.search(r"ISR us=(\d+)", l)[1]), "sample": int(re.search(r"SAMPLE us=(\d+)", l)[1]), "lib": int(re.search(r"LIB us=(\d+)", l)[1]),
                "gap": int(re.search(r"GAP us=(\d+)", l)[1]), "miss": int(re.search(r"MISS=(\d+)", l)[1]),
                    "ovr": int(re.search(r"OVR=(\d+)", l)[1]), "bank": int(re.search(r"BANK=(\d+)", l)[1]), "pos": [int(x) for x in re.findall(r"M\d=(-?\d+)", l)],
                    "eh": re.findall(r"M\d=-?\d+(?:,carry)?,([E-][H-])", l)}
    return None


def fatal(msg):
    out("STOP:", msg)
    s.write(b"\x18")
    raise SystemExit(1)


def wait(states=("Idle",), sec=300):
    end = time.time() + sec
    while time.time() < end:
        st = status()
        if st[0].startswith("Alarm") or st[0] == "none":
            fatal(f"state {st[0]}")
        if st[0] in states:
            return st
        time.sleep(0.1)
    fatal("timeout waiting for " + str(states))


def check(name):
    global worst_isr, fails
    st, mpos = wait()
    c = stat()
    want = [round(m * SPR) + b for m, b in zip(mpos, base)]
    worst_isr = max(worst_isr, c["lib"])
    ok = c["pos"][:2] == want[:2] and c["ovr"] == ovr0 and c["bank"] == bank0 and c["miss"] == miss0 and c["eh"][0] == "EH" and c["eh"][1] == "EH" and "carry" not in c["raw"]
    out("PASS" if ok else "FAIL", name, f"| steps {c['pos'][:2]} | handler {c['us']} us, sample interrupt {c['lib']} us (to PendSV {c['sample']} us), longest gap {c['gap']} us, missed {c['miss'] - miss0}, overruns {c['ovr'] - ovr0}, bank faults {c['bank'] - bank0}" + (" (flash test running)" if "BANKTEST" in c["raw"] else ""))
    if not ok:
        fails += 1
        fatal("check failed: " + c["raw"])
    if c["lib"] > a.isr_limit:
        fatal(f"sample interrupt {c['lib']} us over {a.isr_limit}")
    return c


def move(g, sec=600):
    r = cmd(g)
    if r[-1:] != ["ok"]:
        fatal(f"{g}: {r}")


time.sleep(0.6)
s.write(b"\x18")
time.sleep(1.2)
for _ in lines(0.3):
    pass
cmd("$X")
use = {"0": "1", "1": "255", "744": "3"}
for i in "012":
    use.update({"10" + i: str(SPR), "11" + i: str(a.rpm), "12" + i: str(a.accel)})
for k, v in use.items():
    if cmd(f"${k}={v}")[-1:] != ["ok"]:
        fatal("setting $" + k)
s.write(b"\x18")
time.sleep(2)
for _ in lines(0.3):
    pass
cmd("$X")
cmd("G21G90G94G17G54")
cmd("G10L2P1X0Y0Z0")
st, mpos = wait()
c = stat()
if not c or c["eh"][:2] != ["EH", "EH"]:
    fatal("M0 and M1 not enabled with HLFB, nothing moved: " + str(c and c["raw"]))
base = [p - round(m * SPR) for p, m in zip(c["pos"], mpos)]
ovr0, bank0, miss0 = c["ovr"], c["bank"], c["miss"]
if a.bank_test:
    if cmd(f"$CCBANK={int(a.minutes * 60 + 1200)}")[-1:] != ["ok"]:
        fatal("$CCBANK")
out("start", c["raw"], "| settings", use)
t_start = time.time()

out("--- resolution: 5 motor turns at 60 rpm, one output turn through 5:1")
for g in ("X5", "X0", "Y5", "Y0"):
    move(f"G1{g}F60")
    check(g)
    time.sleep(1)

out("--- speed steps")
for rpm in sorted({300, 750, 1500, a.rpm}):
    v = rpm / 60.0
    d = round(v * v / a.accel + 2 * v, 1)  # ramps plus 2 s cruise
    for g in (f"X{d}", "X0", f"Y{d}", "Y0", f"X{d}Y{d}", "X0Y0"):
        f = rpm * (math.sqrt(2) if "X" in g and "Y" in g else 1)
        move(f"G1{g}F{f:.1f}")
        check(f"{g} at {rpm:.0f} rpm")

out(f"--- random lines and arcs for {a.minutes} min, with feed holds")
end, n, inflight, sent_lines = time.time() + a.minutes * 60, 0, [], 0
x = y = 0.0
while time.time() < end:
    g = []
    for _ in range(40):
        kind = random.random()
        f = random.choice([300, 1000, a.rpm])
        if kind < 0.7:
            x, y = random.uniform(-50, 50), random.uniform(-50, 50)
            g.append(f"G1X{x:.3f}Y{y:.3f}F{f}")
        else:
            r = random.uniform(1, 8)
            cx, cy = x + r * random.choice([-1, 1]), y
            g.append(f"G{random.choice([2, 3])}X{x:.3f}Y{y:.3f}I{cx - x:.3f}J0F{f}")  # full circle
    for line in g:
        while sum(inflight) + len(line) + 1 > 900:
            for l in lines(0.05):
                if l.startswith(("ok", "error")) and inflight:
                    inflight.pop(0)
                    if l != "ok":
                        fatal(f"{l} after {sent_lines} lines")
            if random.random() < 0.002:
                s.write(b"!")
                wait(("Hold:0",), 30)
                time.sleep(0.5)
                s.write(b"~")
            st = status()[0]
            if st.startswith("Alarm"):
                fatal("alarm while streaming")
        s.write((line + "\n").encode())
        inflight.append(len(line) + 1)
        sent_lines += 1
    while inflight:
        for l in lines(0.1):
            if l.startswith(("ok", "error")) and inflight:
                inflight.pop(0)
                if l != "ok":
                    fatal(l)
    n += 1
    check(f"batch {n}, {sent_lines} lines, {(time.time() - t_start) / 60:.1f} min")

move("G0X0Y0")
c = check("back at zero")
cmd("$CCBANK=0")
out(f"DONE: {sent_lines} random lines, longest sample interrupt {worst_isr} us, {(time.time() - t_start) / 60:.1f} min, all checks passed")

"""Back up, restore and verify grblHAL settings ($$), work offsets and the tool table ($#) over USB.

  settings_backup.py COM3 backup [file]   read-only: writes $$, $#, $I to a file (default build/backup/)
  settings_backup.py COM3 verify file     read-only: compares the board with the file
  settings_backup.py COM3 restore file    writes every setting in the file that differs, then G54-G59.3
                                          offsets with G10 L2 and tools (length, radius) with G10 L1,
                                          then verifies

Settings the board has but the file lacks (new ones) are left as they are and listed. Restoring G28/G30
positions would need motion, so non-zero ones are only reported.
"""
import pathlib
import re
import sys
import time

import serial

port, mode = sys.argv[1], sys.argv[2]
s = serial.Serial(port, 115200, timeout=0.2)
time.sleep(0.8)
s.read(10000)


def cmd(text, wait=1.5):
    s.write((text + "\n").encode())
    end, out = time.time() + wait, ""
    while time.time() < end:
        out += s.read(65536).decode(errors="replace")
        if re.search(r"(^|\n)(ok|error:\d+)\r?\n$", out):
            break
    return out


def settings(text):
    return dict(re.findall(r"^\$(\d+)=(.*?)\r?$", text, re.M))


def offsets(text):
    return {m[1]: [float(v) for v in m[2].split(",")] for m in re.finditer(r"\[(G5[4-9](?:\.\d)?|G28|G30):([-\d.,]+)\]", text)}


def tools(text):
    """[T:n|x,y,z,..|r|...] -> {n: offsets + [radius]}"""
    return {int(m[1]): [float(v) for v in m[2].split(",")] + [float(m[3])]
            for m in re.finditer(r"\[T:(\d+)\|([-\d.,]+)\|([-\d.]+)", text)}


def read_file(path):
    t = pathlib.Path(path).read_text()
    parts = re.split(r"^== (\S+)\s*$", t, flags=re.M)
    sec = {parts[i]: parts[i + 1] for i in range(1, len(parts) - 1, 2)}
    return settings(sec.get("$$", "")), offsets(sec.get("$#", "")), tools(sec.get("$#", ""))


def compare(want_s, want_o, want_t):
    have_s, out = settings(cmd("$$", 3)), cmd("$#")
    have_o, have_t = offsets(out), tools(out)
    diff = {k: (v, have_s.get(k)) for k, v in want_s.items() if have_s.get(k) != v}
    new = {k: v for k, v in have_s.items() if k not in want_s}
    odiff = {k: (v, have_o.get(k)) for k, v in want_o.items()
             if [round(x, 3) for x in v] != [round(x, 3) for x in have_o.get(k, [])[:len(v)]]
             or any(abs(x) > 1e-9 for x in have_o.get(k, [])[len(v):])}
    tdiff = {k: (v, have_t.get(k)) for k, v in want_t.items() if [round(x, 3) for x in v] != [round(x, 3) for x in have_t.get(k, [])]}
    return diff, new, odiff, tdiff


if mode == "backup":
    out = {c: cmd(c, 3) for c in ("$$", "$#", "$I")}
    path = pathlib.Path(sys.argv[3] if len(sys.argv) > 3 else f"build/backup/settings-{time.strftime('%Y%m%d-%H%M%S')}.txt")
    path.parent.mkdir(parents=True, exist_ok=True)
    path.write_text("".join(f"== {k}\n{v}\n" for k, v in out.items()))
    print(f"{path}: {len(settings(out['$$']))} settings, {len(offsets(out['$#']))} offsets, {len(tools(out['$#']))} tools")
    sys.exit(0)

want_s, want_o, want_t = read_file(sys.argv[3])
if mode == "restore":
    have = settings(cmd("$$", 3))
    failed = []
    for k, v in want_s.items():
        if k in have and have[k] != v:
            r = cmd(f"${k}={v}", 2)
            if "ok" not in r:
                failed.append((k, v, r.strip()))
    have_o = offsets(cmd("$#"))
    cmd("G21")
    for i, name in enumerate(["G54", "G55", "G56", "G57", "G58", "G59", "G59.1", "G59.2", "G59.3"], start=1):
        same = name in have_o and [round(x, 3) for x in want_o.get(name, [])] == [round(x, 3) for x in have_o[name][:len(want_o.get(name, []))]]             and not any(abs(x) > 1e-9 for x in have_o[name][len(want_o.get(name, [])):])
        if name in want_o and not same:  # G10 is refused in alarm state: only write what differs
            axes = "".join(f"{a}{x:.4f}" for a, x in zip("XYZABC", want_o[name]))
            r = cmd(f"G10 L2 P{i} {axes}")
            if "ok" not in r:
                failed.append((name, axes, r.strip()))
    have_t = tools(cmd("$#"))
    for n, v in want_t.items():
        if [round(x, 3) for x in v] != [round(x, 3) for x in have_t.get(n, [])]:
            words = "".join(f"{a}{x:.4f}" for a, x in zip("XYZABC", v[:-1])) + f"R{v[-1]:.4f}"
            r = cmd(f"G10 L1 P{n} {words}")
            if "ok" not in r:
                failed.append((f"T{n}", words, r.strip()))
    for name in ("G28", "G30"):
        if any(abs(x) > 1e-9 for x in want_o.get(name, [])):
            print(f"{name} was {want_o[name]}: restoring it needs motion, set it again by hand (G28.1/G30.1)")
    if failed:
        print("FAILED to write:", failed)

diff, new, odiff, tdiff = compare(want_s, want_o, want_t)
print(f"{len(want_s)} settings in file: {len(diff)} differ {diff if diff else ''}")
print(f"offsets differ: {odiff if odiff else 'none'}")
print(f"tools differ: {tdiff if tdiff else 'none'}" if want_t else "tools: none in the file")
if new:
    print(f"settings on the board, not in the file (left as they are): {new}")
sys.exit(1 if diff or odiff or tdiff else 0)

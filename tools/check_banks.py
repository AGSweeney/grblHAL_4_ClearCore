"""Checks that code reachable from interrupts is in the lower flash bank.

Settings are erased and written in the upper bank (0x40000-0x80000) while interrupts keep
running; anything they execute or read there stalls them for the duration. This follows
direct calls and branches, and constants loaded from literal pools, from the interrupt entry
points: the vector table, functions grblHAL marks ISR_CODE (section .text.isr) and the
driver's callbacks below. Calls through function pointers are not followed; the MPU check
at run time ($CCSTAT BANK=) covers those.

Roots from ISR_CODE are read from the linker map (<elf>.map): in the ELF the .text.isr input
sections are merged into .text.

Usage: check_banks.py build/clearcore/grblHAL.elf [objdump]
"""
import re
import subprocess
import sys

UPPER = (0x40000, 0x80000)
# Functions grblHAL calls from interrupts through hal/grbl pointers, besides the driver's.
CORE_POINTER_ROOTS = ["stepperEnable"]
# Upper bank addresses that interrupt code loads only to pass to task_add_*/task_delete: the task
# runs later in the foreground. Anything else in the upper bank is an error.
TASK_IDS = {"plan_sync_velocity", "gc_output_message", "execute_warning", "execute_return_from_g30",
            "execute_restore", "execute_probe"}
# Calls that cannot happen in interrupt context: spindle_all_off(true) is the only form called there
# (system.c control_interrupt_handler), and it only calls spindle_set_state when not resetting.
IMPOSSIBLE = {("spindle_all_off", "spindle_set_state")}
# Pinned in the lower bank by name in the linker script, also called from interrupts.
PINNED = ["gc_spindle_get", "report_get_rt_flags_all", "report_add_realtime"]

# Driver functions called from interrupts through pointers (hal, grbl and library callbacks).
DRIVER_ROOTS = [
    "sample_handler", "PendSV_Handler", "MemManagement_Handler", "stepper_wake_up", "stepper_go_idle",
    "stepper_enable", "stepper_cycles_per_tick", "stepper_pulse_start", "control_get_state",
    "limits_get_state", "coolantGetState", "coolantSetState", "irq_enable", "irq_disable",
    "bits_set_atomic", "bits_clear_atomic", "value_set_atomic", "get_elapsed_ticks", "get_micros",
    "rx_cancel", "rx_flush", "read_char", "enqueue_rt", "suspend_input", "rx_free", "rx_count",
]

elf = sys.argv[1]
objdump = sys.argv[2] if len(sys.argv) > 2 else "arm-none-eabi-objdump"
nm = objdump.replace("objdump", "nm")

syms = {}
for line in subprocess.run([nm, "-n", "--defined-only", elf], capture_output=True, text=True, check=True).stdout.splitlines():
    p = line.split()
    if len(p) == 3 and p[1] in "tTwW":
        syms.setdefault(p[2], int(p[0], 16) & ~1)

dis = subprocess.run([objdump, "-d", "--no-show-raw-insn", elf], capture_output=True, text=True, check=True).stdout
funcs, cur, start = {}, None, {}
for line in dis.splitlines():
    m = re.match(r"^([0-9a-f]+) <(.+)>:$", line)
    if m:
        cur = m[2]
        start[cur] = int(m[1], 16)
        funcs[cur] = {"calls": set(), "words": set()}
        continue
    if cur is None:
        continue
    m = re.search(r"\s(?:bl|blx|b|b\.w|b\.n|beq|bne|bcs|bcc|bhi|bls|bge|blt|bgt|ble|bmi|bpl|cbz|cbnz)[\w.]*\s+(?:r\d+, )?([0-9a-f]+) <([^>+]+)", line)
    if m:
        funcs[cur]["calls"].add(m[2])
    m = re.search(r"\.word\s+0x([0-9a-f]+)", line)
    if m:
        funcs[cur]["words"].add(int(m[1], 16))

# Vector table: words at the start of exception_table.
vt = subprocess.run([objdump, "-s", "-j", ".text", "--start-address=0x4000", "--stop-address=0x4200", elf],
                    capture_output=True, text=True, check=True).stdout
by_addr = {v: k for k, v in syms.items()}
roots = set()
for line in vt.splitlines()[4:]:
    for w in line.split()[1:5]:
        if len(w) == 8:
            a = int.from_bytes(bytes.fromhex(w), "little") & ~1
            if a in by_addr:
                roots.add(by_addr[a])

roots.discard("Reset_Handler")  # Reset entry: the foreground, which may use the upper bank.
# ISR_CODE functions: the symbols defined inside .text.isr input sections of the map.
isr = []
lines_ = open(elf + ".map", errors="replace").read().splitlines()
for i, line in enumerate(lines_):
    m = re.match(r"^ \.text\.isr\S*\s+0x([0-9a-f]+)\s+0x([0-9a-f]+)", line)
    if not m and re.match(r"^ \.text\.isr\S*$", line) and i + 1 < len(lines_):
        m = re.match(r"^\s+0x([0-9a-f]+)\s+0x([0-9a-f]+)", lines_[i + 1])
    if m:
        isr.append((int(m[1], 16), int(m[1], 16) + int(m[2], 16)))
isr_roots = {f for f, a in start.items() if any(lo <= a < hi for lo, hi in isr)}
if len(isr_roots) < 20:
    print(f"only {len(isr_roots)} ISR_CODE functions found in the map: check the ISR_CODE definition")
    sys.exit(1)
roots |= isr_roots
roots |= {r for r in DRIVER_ROOTS + CORE_POINTER_ROOTS + PINNED if r in funcs}
missing = [r for r in DRIVER_ROOTS + CORE_POINTER_ROOTS + PINNED if r not in funcs]

seen, todo, path = set(), list(roots), {r: None for r in roots}
while todo:
    f = todo.pop()
    if f in seen or f not in funcs:
        continue
    seen.add(f)
    for g in funcs[f]["calls"]:
        if (f, g) in IMPOSSIBLE:
            continue
        if g not in path:
            path[g] = f
        todo.append(g)


def chain(f):
    c = []
    while f is not None and len(c) < 12:
        c.append(f)
        f = path.get(f)
    return " <- ".join(c)


bad = sorted(f for f in seen if UPPER[0] <= start.get(f, 0) < UPPER[1])
data = sorted({(f, w) for f in seen for w in funcs[f]["words"] if UPPER[0] <= w < UPPER[1] and f not in bad
               and by_addr.get(w & ~1) not in TASK_IDS})
print(f"{len(roots)} entry points ({len(isr_roots)} ISR_CODE), {len(seen)} functions reachable from interrupts")
if missing:
    print("driver roots not found (renamed?):", ", ".join(missing))
for f in bad:
    print(f"UPPER BANK CODE  {start[f]:#07x} {f}: {chain(path.get(f))}")
for f, w in data:
    print(f"UPPER BANK DATA  {w:#07x} ({by_addr.get(w & ~1, '?')}) loaded by {f}: {chain(path.get(f))}")
sys.exit(1 if bad or data or missing else 0)

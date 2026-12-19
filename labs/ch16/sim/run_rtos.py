"""Run the RD-1 FreeRTOS bench in Renode and check what it did (Lab 16.1).

    python3 labs/ch16/sim/run_rtos.py              # all five builds
    python3 labs/ch16/sim/run_rtos.py flight pf_sem # only some

Builds (labs/ch16/fw, `make NAME=... EXTRA=...`):
  flight    seven-task flight skeleton, 2 s, timing report, trace, samples
  fault1    the nav task waits for ever at 1 s: the watchdog must reset
  fault2    a division by zero at 1 s: HardFault, black box, reset
  pf_sem    Mars Pathfinder replay with a binary semaphore: resets
  pf_mutex  the same with a mutex (priority inheritance): no reset

Renode (tools/renode) runs each ELF on a simulated STM32F407 for a few virtual
seconds. It is instruction-accurate, not cycle-accurate: 168 million
instructions per virtual second. Times are a guide; measure the real ones on a
board (README, part 2). Renode does not model the RCC reset flags, so every
boot reports "power-on"; the black box (RAM kept across the reset) still says
why it reset.
"""
import csv
import os
import re
import shutil
import subprocess
import sys
from pathlib import Path

sys.dont_write_bytecode = True
HERE = Path(__file__).resolve().parent
LAB = HERE.parent
ROOT = LAB.parents[1]
FW = LAB / "fw"
RES = LAB / "results"
RENODE_DIR = next((ROOT / "tools" / "renode").glob("renode_*"), None)
HOME = ROOT / "tools" / "renode" / "home"
ARM = next((ROOT / "tools" / "arm").glob("*/bin"), None)
SW_PER_US = 84.0                       # TIM5 stopwatch counts per microsecond

BUILDS = {                             # name: (make EXTRA, virtual seconds)
    "flight":   ("", 2.4),
    "fault1":   ("-DFAULT=1", 1.4),
    "fault2":   ("-DFAULT=2", 1.4),
    "pf_sem":   ("-DPATHFINDER=1", 0.45),
    "pf_mutex": ("-DPATHFINDER=2", 0.45),
}


def build(name, extra):
    subprocess.run(["make", "-s", f"NAME={name}", f"EXTRA={extra}"], cwd=FW, check=True,
                   stdout=subprocess.DEVNULL)
    return FW / "build" / name / "rd1_rtos.elf"


def env():
    (HOME / "tmp").mkdir(parents=True, exist_ok=True)
    return dict(os.environ, HOME=str(HOME), TMPDIR=str(HOME / "tmp"))


def run_renode(name, elf, seconds):
    tmp = RES / "tmp"
    tmp.mkdir(parents=True, exist_ok=True)
    uart = tmp / f"{name}_uart.txt"
    uart.unlink(missing_ok=True)
    script = tmp / f"{name}.resc"
    script.write_text("\n".join([
        'mach create "rd1"',
        f"machine LoadPlatformDescription @{FW / 'renode' / 'rd1_rtos.repl'}",
        f"sysbus LoadELF @{elf}",
        f"sysbus.usart2 CreateFileBackend @{uart} true",
        "logLevel 3",
        'emulation SetGlobalQuantum "0.00001"',
        f'emulation RunFor "{seconds}"',
        "quit", ""]))
    cmd = ["nice", "-n", "10", "./renode", "--disable-xwt", "--console", "--plain", str(script)]
    # stdin from /dev/null: the script ends with quit, so the console may close
    subprocess.run(cmd, cwd=RENODE_DIR, env=env(), stdin=subprocess.DEVNULL,
                   capture_output=True, text=True, timeout=900)
    text = uart.read_text(errors="replace")
    (RES / f"{name}_uart.txt").write_text(text)
    shutil.rmtree(tmp, ignore_errors=True)
    for d in (HOME / "tmp").glob("renode-*"):
        shutil.rmtree(d, ignore_errors=True)
    return text


# ------------------------------------------------------------------ parsing
def boots(text):
    """Split the UART text at each boot banner."""
    parts = re.split(r"\r?\nRD-1 RTOS bench", text)
    return [p for p in parts if p.strip()]


def trace(text):
    ev = []
    for m in re.finditer(r"^T 0x([0-9A-F]+) (\d+) (\d+) (\d+)", text, re.M):
        ev.append((int(m[1], 16) / SW_PER_US, int(m[2]), int(m[3]), int(m[4])))
    return ev


def task_table(text):
    rows = []
    for m in re.finditer(r"^(\w+)\s+(\d+)\s+(\d+)\s+(\d+)\s+(\d+)\s+(\d+)\s+([\d.]+)\s+"
                         r"([\d.]+)\s+([\d.]+)\s+(\d+)\s+([\d.]+)\r?$", text, re.M):
        rows.append(dict(task=m[1], prio=int(m[2]), period_ms=int(m[3]), work_us=int(m[4]),
                         runs=int(m[5]), late=int(m[6]), r_avg_us=float(m[7]),
                         r_max_us=float(m[8]), s_max_us=float(m[9]), stack_pct=int(m[10]),
                         cpu_pct=float(m[11])))
    return rows


def write_csv(path, rows, header):
    with open(path, "w", newline="") as f:
        w = csv.writer(f)
        w.writerow(header)
        w.writerows(rows)


def addr2line(elf, pc):
    tool = ARM / "arm-none-eabi-addr2line"
    r = subprocess.run([str(tool), "-e", str(elf), "-f", "-p", hex(pc)], capture_output=True,
                       text=True)
    out = r.stdout.strip()
    return re.sub(r"/\S*/labs/", "labs/", out)


# ------------------------------------------------------------------ checks
def check(cond, msg, fails):
    print(("  ok   " if cond else "  FAIL ") + msg)
    if not cond:
        fails.append(msg)


def flight(text, fails):
    rows = task_table(text)
    write_csv(RES / "flight_tasks.csv", [list(r.values()) for r in rows], list(rows[0].keys()))
    ev = trace(text)
    write_csv(RES / "flight_trace.csv", [(f"{t:.3f}", k, task, a) for t, k, task, a in ev],
              ["t_us", "kind", "task", "arg"])
    samples = [tuple(int(x) / 10 for x in m.groups())
               for m in re.finditer(r"^S (\d+) (\d+)", text, re.M)]
    write_csv(RES / "flight_rate_samples.csv", samples, ["response_us", "start_latency_us"])
    load = float(re.search(r"CPU load ([\d.]+) %", text)[1])
    per = re.search(r"rate period min ([\d.]+) max ([\d.]+) us, loops missed (\d+), "
                    r"log records dropped (\d+)", text)
    print(f"  CPU load {load} %, rate period {per[1]}..{per[2]} us, missed {per[3]}")
    for r in rows:
        print(f"  {r['task']:7s} R avg {r['r_avg_us']:8.1f}  R max {r['r_max_us']:8.1f}  "
              f"S max {r['s_max_us']:7.1f} us  late {r['late']}")
    check(len(rows) == 7, "seven tasks reported", fails)
    check(all(r["late"] == 0 for r in rows), "no task missed a deadline", fails)
    check(per[3] == "0" and per[4] == "0", "no rate loop missed, no log record dropped", fails)
    check(rows[0]["r_max_us"] < 200, "rate loop response under 200 us", fails)
    check(len(samples) >= 1900, f"{len(samples):,} rate-loop samples", fails)
    check(25 < load < 35, "CPU load near the 30 % budget", fails)
    check(len(ev) > 1000, "trace recorded", fails)


def fault(name, text, elf, fails):
    b = boots(text)
    print(f"  {len(b)} boots")
    check(len(b) >= 2, "the chip reset and booted again", fails)
    if len(b) < 2:
        return
    note = re.search(r"black box: (.+)", b[1])
    fed = re.search(r"watchdog last fed at (\d+) ms, last alive at (\d+) ms", b[1])
    print("  " + note[0].strip())
    print("  " + fed[0].strip())
    lines = [note[0].strip(), fed[0].strip()]
    if name == "fault1":
        check("task starved" in note[1] and '"nav"' in note[1], "black box names nav", fails)
        gap = int(fed[2]) - int(fed[1])
        check(95 <= gap <= 105, f"watchdog reset {gap} ms after it was last fed (100 ms)",
              fails)
    else:
        pc = int(re.search(r"PC 0x([0-9A-F]+)", note[1])[1], 16)
        cfsr = int(re.search(r"CFSR 0x([0-9A-F]+)", note[1])[1], 16)
        where = addr2line(elf, pc)
        print("  PC is at " + where)
        lines.append("PC is at " + where)
        check(cfsr == 0x02000000, "CFSR says DIVBYZERO (bit 25)", fails)
        check("flight.c" in where, "the PC points into flight.c", fails)
    (RES / f"{name}_summary.txt").write_text("\n".join(lines) + "\n")


def pathfinder(name, text, fails):
    b = boots(text)
    resets = text.count("-> reset")
    cyc = [(int(m[1]), float(m[2]), float(m[3])) for m in re.finditer(
        r"cycle\s+(\d+): bc_dist waited\s+([\d.]+) us for the pipe, finished\s+([\d.]+)", b[0])]
    write_csv(RES / f"{name}_cycles.csv", cyc, ["cycle", "wait_us", "finish_us"])
    ev = trace(b[0])
    write_csv(RES / f"{name}_trace.csv", [(f"{t:.3f}", k, task, a) for t, k, task, a in ev],
              ["t_us", "kind", "task", "arg"])
    print(f"  {len(b)} boots, {resets} resets, longest wait "
          f"{max(c[1] for c in cyc):.1f} us, {len(ev)} trace events")
    if name == "pf_sem":
        check(resets >= 2, "bc_sched reset the computer again and again", fails)
        check("deadline missed, task \"bc_dist\"" in text, "black box: bc_dist deadline", fails)
    else:
        check(resets == 0, "no reset with priority inheritance", fails)
        check(max(c[1] for c in cyc) < 2100, "bc_dist waits at most ~2 ms", fails)
        check(any(e[1] == 6 for e in ev), "trace shows a priority change (inheritance)", fails)


def sizes(names):
    rows = []
    for n in names:
        elf = FW / "build" / n / "rd1_rtos.elf"
        out = subprocess.run([str(ARM / "arm-none-eabi-size"), "-A", "-d", str(elf)],
                             capture_output=True, text=True).stdout
        sec = {m[1]: int(m[2]) for m in re.finditer(r"^(\.\S+)\s+(\d+)", out, re.M)}
        flash = sec.get(".isr_vector", 0) + sec.get(".text", 0) + sec.get(".data", 0)
        ram = sec.get(".data", 0) + sec.get(".bss", 0) + sec.get(".noinit", 0)
        rows.append((n, flash, ram))
    write_csv(RES / "sizes.csv", rows, ["build", "flash_bytes", "ram_bytes"])
    for r in rows:
        print(f"  {r[0]:9s} flash {r[1]:6,d} B  RAM {r[2]:6,d} B")


def main():
    if RENODE_DIR is None or ARM is None:
        sys.exit("needs tools/renode and tools/arm (see labs/ch15/README.md)")
    names = sys.argv[1:] or list(BUILDS)
    RES.mkdir(exist_ok=True)
    fails = []
    for n in names:
        extra, secs = BUILDS[n]
        print(f"{n}: build, run {secs} s in Renode")
        elf = build(n, extra)
        text = run_renode(n, elf, secs)
        if n == "flight":
            flight(text, fails)
        elif n.startswith("fault"):
            fault(n, text, elf, fails)
        else:
            pathfinder(n, text, fails)
    sizes(names)
    print("all checks passed" if not fails else f"{len(fails)} checks FAILED")
    sys.exit(1 if fails else 0)


if __name__ == "__main__":
    main()

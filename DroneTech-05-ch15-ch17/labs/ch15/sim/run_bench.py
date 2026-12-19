"""Run the RD-1 bench firmware in Renode and check what it did (Lab 15.1, part 1).

    python3 labs/ch15/sim/run_bench.py            # build, run 1.2 s, analyse
    python3 labs/ch15/sim/run_bench.py --gdb      # also record a GDB session

What it does:
  1. builds labs/ch15/fw with `make` (GNU Arm toolchain in tools/arm);
  2. runs the ELF in Renode (tools/renode) on an STM32F407 with the ICM-42688-P
     model of fw/renode/icm42688.cs on SPI1, for 1.2 s of virtual time;
  3. saves the UART output (results/bench_uart.txt) and the SPI trace
     (results/bench_spi.csv), decodes every IMU sample (bench_samples.csv) and
     the interrupt timeline (bench_timeline.csv);
  4. checks: WHO_AM_I, one sample per millisecond, no overruns, DShot frames
     and checksums, the CCR values against the timer clock.

Renode is instruction-accurate, not cycle-accurate: it runs 168 million
instructions per virtual second here and its SPI moves bytes instantly. Use the
times it reports as a guide; measure the real ones on the board (part 2).
"""
import argparse
import os
import re
import shutil
import socket
import subprocess
import sys
import time
from pathlib import Path

sys.dont_write_bytecode = True
HERE = Path(__file__).resolve().parent
LAB = HERE.parent
ROOT = LAB.parents[1]
FW = LAB / "fw"
RES = LAB / "results"
RENODE_DIR = next((ROOT / "tools" / "renode").glob("renode_*"), None)
HOME = ROOT / "tools" / "renode" / "home"          # Renode's settings and temp files stay here
GDB = next((ROOT / "tools" / "arm").glob("*/bin/arm-none-eabi-gdb"), None)
F_TIM5 = 84e6                                      # stopwatch ticks per second


def build():
    subprocess.run(["make", "-s"], cwd=FW, check=True)
    return FW / "build" / "rd1_bench.elf"


def resc(elf, seconds, tmp, gdb_port=None):
    lines = [
        'mach create "rd1"',
        f"include @{FW / 'renode' / 'icm42688.cs'}",
        f"machine LoadPlatformDescription @{FW / 'renode' / 'rd1_bench.repl'}",
        f"sysbus LoadELF @{elf}",
        f'sysbus.spi1.imu TraceFile "{tmp / "spi.csv"}"',
        f"sysbus.usart2 CreateFileBackend @{tmp / 'uart.txt'} true",
        "logLevel 3",
        'emulation SetGlobalQuantum "0.00001"',
    ]
    if gdb_port:
        lines += [f"machine StartGdbServer {gdb_port}"]
    else:
        lines += [f'emulation RunFor "{seconds}"', "quit"]
    path = tmp / "bench.resc"
    path.write_text("\n".join(lines) + "\n")
    return path


def env():
    HOME.mkdir(parents=True, exist_ok=True)
    (HOME / "tmp").mkdir(exist_ok=True)
    return dict(os.environ, HOME=str(HOME), TMPDIR=str(HOME / "tmp"))


def run_renode(script, timeout=300):
    if RENODE_DIR is None:
        sys.exit("Renode not found in tools/renode (see labs/ch15/README.md)")
    cmd = ["nice", "-n", "10", "./renode", "--disable-xwt", "--console", "--plain", str(script)]
    r = subprocess.run(cmd, cwd=RENODE_DIR, env=env(), capture_output=True, text=True, timeout=timeout)
    return r.stdout + r.stderr


def clean_tmp():
    for d in (HOME / "tmp").glob("renode-*"):
        shutil.rmtree(d, ignore_errors=True)


def gdb_session(elf, tmp, port=3333):
    """Start Renode with a GDB server, run a scripted GDB session, save its transcript."""
    if GDB is None:
        sys.exit("arm-none-eabi-gdb not found in tools/arm")
    script = resc(elf, 0, tmp, gdb_port=port)
    cmd = ["nice", "-n", "10", "./renode", "--disable-xwt", "--console", "--plain", str(script)]
    # stdin stays open: Renode's console quits (and stops the GDB server) at end of input
    ren = subprocess.Popen(cmd, cwd=RENODE_DIR, env=env(), stdin=subprocess.PIPE,
                           stdout=subprocess.PIPE, stderr=subprocess.STDOUT, text=True)
    try:
        for _ in range(240):                            # wait for Renode's GDB server
            try:
                socket.create_connection(("127.0.0.1", port), timeout=1).close()
                break
            except OSError:
                time.sleep(0.5)
        else:
            ren.terminate()                             # our own Renode, by handle
            out = ren.communicate(timeout=20)[0]
            sys.exit("Renode's GDB server did not start:\n" + out[-1500:])
        time.sleep(1)
        gcmds = [
            "set pagination off", "set confirm off", "set print pretty off",
            f"target remote :{port}",
            "break DMA2_Stream0_IRQHandler", "continue", "bt",
            "info registers pc sp lr xpsr",
            "print started", "print/x imu_rx",
            "x/4wx 0x40026400",
            "print/x ((SPI_t *)0x40013000)->CR2",
            "delete", "break dshot_fill", "continue",
            "print value[0]@4", "finish",
            "print/x dshot_buf[0]@8",
            "monitor quit",
        ]
        shown = sum((["-ex", f"echo \\n(gdb) {c}\\n", "-ex", c] for c in gcmds), [])
        args = [str(GDB), "-q", "-nx", "-batch"] + shown + [str(elf)]
        g = subprocess.run(args, capture_output=True, text=True, timeout=120)
        transcript = g.stdout + g.stderr
    finally:
        try:
            ren.stdin.close()
            ren.wait(timeout=20)
        except subprocess.TimeoutExpired:
            ren.terminate()                             # our own Renode only, by handle
            ren.wait(timeout=10)
    if "could not connect" in transcript or "imu_rx" not in transcript:
        sys.exit("GDB session failed:\n" + transcript[-600:])
    (RES / "gdb_session.txt").write_text(transcript)
    print("wrote results/gdb_session.txt")


def be16(b, i):
    v = (b[i] << 8) | b[i + 1]
    return v - 65536 if v >= 32768 else v


def analyse(uart, spi_lines):
    RES.mkdir(exist_ok=True)
    (RES / "bench_uart.txt").write_text(uart)
    ok = True

    def check(cond, msg):
        nonlocal ok
        print(("  ok   " if cond else "  FAIL ") + msg)
        ok &= bool(cond)

    print("UART output:")
    print("  " + "\n  ".join(uart.strip().splitlines()))
    print("checks:")
    check("168 MHz from PLL" in uart, "clock: PLL at 168 MHz")
    check("WHO_AM_I 0x47" in uart, "IMU answers WHO_AM_I = 0x47")
    m = re.search(r"overruns (\d+)", uart)
    check(m and int(m.group(1)) == 0, "no overrun: every sample finished before the next tick")

    # SPI trace -> samples
    rows = []
    for line in spi_lines:
        t, n, mosi, miso = line.split(",")
        mo = [int(x, 16) for x in mosi.split()]
        mi = [int(x, 16) for x in miso.split()]
        if int(n) == 15 and mo[0] == 0x9D:              # burst read from TEMP_DATA1
            d = mi[1:]
            rows.append([float(t), be16(d, 0) / 132.48 + 25,
                         *[be16(d, 2 + 2 * k) / 2048 for k in range(3)],
                         *[be16(d, 8 + 2 * k) / 16.4 for k in range(3)]])
    with open(RES / "bench_samples.csv", "w") as f:
        f.write("t_us,temp_C,ax_g,ay_g,az_g,gx_dps,gy_dps,gz_dps\n")
        for r in rows:
            f.write(",".join(f"{v:.4f}" for v in r) + "\n")
    t = [r[0] for r in rows]
    dt = [b - a for a, b in zip(t, t[1:])]
    check(len(rows) >= 1150, f"{len(rows)} burst reads in {t[-1] / 1e6:.3f} s of virtual time")
    check(max(abs(x - 1000) for x in dt) < 1.0,
          f"read interval {min(dt):.2f} to {max(dt):.2f} us (quantum 10 us limits the stamp)")

    # DShot frames and CCR values
    ccr = {}
    for m in re.finditer(r"m(\d) value +(\d+) frame 0x([0-9A-F]{4}) CCR ([\d ]+)", uart):
        k, val, frame, slots = int(m.group(1)), int(m.group(2)), int(m.group(3), 16), m.group(4).split()
        v = (val << 1)
        crc = (v ^ (v >> 4) ^ (v >> 8)) & 0xF
        check(frame == ((v << 4) | crc), f"motor {k}: value {val} -> frame 0x{frame:04X}, checksum {crc:X}")
        bits = "".join("1" if int(x) == 210 else "0" for x in slots[:16])
        check(int(bits, 2) == frame and slots[16:] == ["0", "0"], f"motor {k}: 18 CCR slots encode the frame")
        ccr[k] = slots
    check("ARR 279 T0H 105 T1H 210" in uart, "DShot600 at 168 MHz: 280 counts, 1 = 210 (75 %), 0 = 105 (37.5 %)")

    # timeline
    tl = re.findall(r"^tl (\d+) (\d+) (\d+) (\d+) (\d+)", uart, re.M)
    with open(RES / "bench_timeline.csv", "w") as f:
        f.write("sample,tick_us,dma_done_us,work_start_us,work_end_us\n")
        for row in tl:
            k, *ts = map(int, row)
            f.write(f"{k}," + ",".join(f"{x / F_TIM5 * 1e6:.3f}" for x in ts) + "\n")
    if tl:
        k, a, b, c, d = map(int, tl[1])
        base = a
        print(f"  timeline of sample {k} (us after its tick): DMA done {(b - base) / 84:.2f}, "
              f"work {(c - base) / 84:.2f} to {(d - base) / 84:.2f}")
    print("all checks passed" if ok else "SOME CHECKS FAILED")
    return ok


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--seconds", default="1.2")
    ap.add_argument("--gdb", action="store_true")
    a = ap.parse_args()
    elf = build()
    tmp = HOME / "tmp" / "bench"
    if tmp.exists():
        shutil.rmtree(tmp)
    tmp.mkdir(parents=True)
    out = run_renode(resc(elf, a.seconds, tmp))
    (RES).mkdir(exist_ok=True)
    (RES / "bench_renode_log.txt").write_text(out)
    uart = (tmp / "uart.txt").read_text() if (tmp / "uart.txt").exists() else ""
    spi = (tmp / "spi.csv").read_text().splitlines() if (tmp / "spi.csv").exists() else []
    (RES / "bench_spi.csv").write_text("t_us,bytes,mosi,miso\n" + "\n".join(spi) + "\n")
    good = analyse(uart, spi)
    if a.gdb:
        shutil.rmtree(tmp)
        tmp.mkdir()
        gdb_session(elf, tmp)
    shutil.rmtree(tmp, ignore_errors=True)
    clean_tmp()
    sys.exit(0 if good else 1)


if __name__ == "__main__":
    main()

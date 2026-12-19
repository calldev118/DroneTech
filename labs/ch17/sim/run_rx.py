"""Run RD-1's receiver bench in Renode and check what it did (Lab 17.2).

    python3 labs/ch17/sim/run_rx.py          # the three modes
    python3 labs/ch17/sim/run_rx.py 2        # only RC_MODE=2

Renode (tools/renode) runs the firmware on a simulated STM32F407. This script
plays the receiver: a Renode script writes CRSF frames into USART3 every 4 ms
of virtual time (250 Hz, as ExpressLRS at 250 Hz), with link statistics after
every 25th frame, and these events:

    0.50 s   one bit flipped in a frame            -> CRC error, frame dropped
    0.70 s   a frame cut short (last 6 bytes lost) -> resynchronised
    1.00 s   link lost: no frames for 0.5 s        -> failsafe after 300 ms
    1.50 s   link back                             -> failsafe ends

Renode's UART model delivers the bytes at the baud rate the firmware set
(26 bytes in 0.62 ms), once rd1_rx.repl gives it its 42 MHz clock. The
receiver's clock here runs 0.05 % slow (a frame every 4.002 ms), so that its
frames slide through every phase of the flight controller's 1 ms loop within
the two seconds; on a drone this sliding takes minutes, but it happens.
Latencies are measured from the moment the last byte of a frame arrived.
"""
import csv
import math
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
sys.path.insert(0, str(LAB / "proto"))
import rc  # noqa: E402

FW = LAB / "fw"
RES = LAB / "results"
REPL = FW / "renode" / "rd1_rx.repl"
RENODE_DIR = next((ROOT / "tools" / "renode").glob("renode_*"), None)
HOME = ROOT / "tools" / "renode" / "home"
PERIOD = 0.004 * 1.0005                 # receiver clock 0.05 % slow
T_FIRST, T_STOP, T_END = 0.100, 2.000, 2.200
LOSS = (1.000, 1.500)


def sticks(t):
    roll = 1500 + 250 * math.sin(2 * math.pi * 2.0 * t)
    pitch = 1500 + 150 * math.cos(2 * math.pi * 2.0 * t)
    return [roll, pitch, 1420, 1500, 1900, 1000] + [1500] * 10


def schedule():
    """(time, bytes, note) for every frame the 'receiver' sends."""
    out, k, i = [], 0, 0
    while True:
        t = T_FIRST + i * PERIOD
        if t >= T_STOP:
            return out
        i += 1
        if LOSS[0] <= t < LOSS[1]:
            continue
        ch = [rc.us_to_crsf(v) for v in sticks(t)]
        f = rc.crsf_rc(ch)
        note = ""
        if i == 101:                          # at 0.50 s
            b = bytearray(f)
            b[12] ^= 0x10
            f, note = bytes(b), "bit flipped"
        if i == 151:                          # at 0.70 s
            f, note = f[:-6], "cut short"
        if k % 25 == 24:
            f += rc.crsf_link(lq=97, rssi1=61, snr=8)
        out.append((t, f, note, ch))
        k += 1


def build(mode):
    subprocess.run(["make", "-s", f"RC_MODE={mode}"], cwd=FW, check=True,
                   stdout=subprocess.DEVNULL)
    return FW / "build" / f"mode{mode}" / "rx.elf"


def env():
    (HOME / "tmp").mkdir(parents=True, exist_ok=True)
    return dict(os.environ, HOME=str(HOME), TMPDIR=str(HOME / "tmp"))


def run(mode, elf, frames):
    tmp = RES / "tmp"
    tmp.mkdir(parents=True, exist_ok=True)
    uart = tmp / f"rx{mode}_uart.txt"
    uart.unlink(missing_ok=True)
    lines = ['mach create "rd1"', f"machine LoadPlatformDescription @{REPL}",
             f"sysbus LoadELF @{elf}", f"sysbus.usart2 CreateFileBackend @{uart} true",
             "logLevel 3", 'emulation SetGlobalQuantum "0.00001"']
    now = 0.0
    for t, f, _, _ in frames:
        if t > now:
            lines.append(f'emulation RunFor "{t - now:.7f}"')
            now = t
        lines += [f"sysbus.usart3 WriteChar 0x{b:02X}" for b in f]
    lines += [f'emulation RunFor "{T_END - now:.7f}"', "quit", ""]
    script = tmp / f"rx{mode}.resc"
    script.write_text("\n".join(lines))
    cmd = ["nice", "-n", "10", "./renode", "--disable-xwt", "--console", "--plain", str(script)]
    subprocess.run(cmd, cwd=RENODE_DIR, env=env(), stdin=subprocess.DEVNULL,
                   capture_output=True, text=True, timeout=1800)
    text = uart.read_text(errors="replace")
    (RES / f"rx_mode{mode}_uart.txt").write_text(text)
    shutil.rmtree(tmp, ignore_errors=True)
    for d in (HOME / "tmp").glob("renode-*"):
        shutil.rmtree(d, ignore_errors=True)
    return text


def check(mode, text, frames):
    r = {}
    for key, pat in (("used", r"frames used (\d+)"), ("never", r"frames never used (\d+)"),
                     ("ok", r"parser ok (\d+)"), ("crc", r" crc (\d+)"), ("len", r" len (\d+)"),
                     ("range", r" range (\d+)"), ("skipped", r"skipped (\d+)"),
                     ("overruns", r"overruns (\d+)"), ("fs_on", r"failsafe on (\d+)"),
                     ("fs_off", r" off (\d+)"), ("lq", r"link lq (\d+)")):
        m = re.search(pat, text)
        r[key] = int(m[1]) if m else None
    m = re.search(r"latency us min ([\d.]+) avg ([\d.]+) max ([\d.]+)", text)
    r["lat"] = tuple(float(v) for v in m.groups()) if m else None
    lat = [int(v) / 10 for line in re.findall(r"^L (.*)$", text, re.M) for v in line.split()]
    # channel samples: compare with what was sent just before
    sent = [(t, ch) for t, _, note, ch in frames if not note]
    bad = 0
    for m in re.finditer(r"^C\s+(\d+)\s+(\d+)\s+(\d+)\s+(\d+)\s+(\d+)", text, re.M):
        t_ms = int(m[1])
        prev = [ch for t, ch in sent if t * 1000 <= t_ms + 0.5][-2:]
        wants = [[(v * 5) // 8 + 880 for v in ch[:4]] for ch in prev]
        if [int(m[i]) for i in range(2, 6)] not in wants:
            bad += 1
    r["samples"] = len(re.findall(r"^C ", text, re.M))
    r["bad_samples"] = bad
    r["sent"] = len(frames)
    return r, lat


def main(modes):
    RES.mkdir(exist_ok=True)
    frames = schedule()
    good = sum(1 for f in frames if not f[2])
    lines = [f"Lab 17.2: RD-1 receiver bench in Renode, {len(frames)} frames sent "
             f"({good} good, 1 with a flipped bit, 1 cut short), link lost "
             f"{LOSS[0]:.2f}-{LOSS[1]:.2f} s", ""]
    rows = []
    for mode in modes:
        elf = build(mode)
        text = run(mode, elf, frames)
        r, lat = check(mode, text, frames)
        rows += [[mode, v] for v in lat]
        name = {0: "poll every 10 ms", 1: "poll every 1 ms", 2: "parse in interrupt"}[mode]
        lines.append(f"mode {mode} ({name}): used {r['used']} frames, never used {r['never']}; "
                     f"parser ok {r['ok']}, CRC errors {r['crc']}, length errors {r['len']}, "
                     f"skipped bytes {r['skipped']}, overruns {r['overruns']}")
        if r["lat"]:
            lines.append(f"   latency last byte -> loop has channels: min {r['lat'][0]} "
                         f"avg {r['lat'][1]} max {r['lat'][2]} us; failsafe on at "
                         f"{r['fs_on']} ms, off at {r['fs_off']} ms; last LQ {r['lq']} %; "
                         f"channel samples {r['samples']}, wrong {r['bad_samples']}")
        else:
            lines.append("   NO REPORT: the firmware did not finish (see the UART file)")
        # two CRC errors: the flipped frame, and the cut frame (it swallowed the
        # start of the next one, which is then found again: resynchronisation)
        ok = (r["lat"] is not None and r["crc"] == 2 and r["bad_samples"] == 0
              and r["used"] + r["never"] == good and r["overruns"] == 0
              and r["fs_on"] and 1295 <= r["fs_on"] <= 1305 and 1500 <= r["fs_off"] <= 1512)
        lines.append("   checks " + ("passed" if ok else "FAILED"))
    with open(RES / "rx_latency.csv", "w", newline="") as f:
        w = csv.writer(f)
        w.writerow(["mode", "latency_us"])
        w.writerows(rows)
    text = "\n".join(lines) + "\n"
    out = RES / "rx_summary.txt"
    if len(modes) == 3:
        out.write_text(text)
    print(text)


if __name__ == "__main__":
    main([int(a) for a in sys.argv[1:]] or [0, 1, 2])

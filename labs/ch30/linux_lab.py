"""Lab 30.1: how on time is Linux? A 1 kHz loop in C and in Python on the book's machine.

    tools/venv/bin/python labs/ch30/linux_lab.py        # about 2.5 min, almost no CPU

Each run asks for a wake-up every 1 ms for 30 s and records how late each wake-up was
(linux/jitter.c for C; loop_python() below for Python). Four runs:
  C, default timer slack (50 us), nice 0      what an ordinary program gets
  C, timer slack 1 ns, nice 0                 Linux told not to delay us on purpose
  C, timer slack 1 ns, nice 15                the same at low priority (a busy computer)
  Python, nice 0                              the same loop in an interpreted language
Also records the kernel's settings (preemption model, tick rate) and whether this user
may use the real-time scheduler. Writes results/linux.json and results/linux_series.npz.
"""
import json
import os
import platform
import resource
import subprocess
import sys
import time
from pathlib import Path

import numpy as np

HERE = Path(__file__).resolve().parent
RES, BUILD = HERE / "results", HERE / "build"
RATE, SECS = 1000, 30


def loop_python(rate, secs):
    """The same absolute-deadline loop as jitter.c, in Python."""
    period = int(1e9 / rate)
    late = np.empty(int(rate * secs), dtype=np.int64)
    nxt = time.monotonic_ns()
    for i in range(len(late)):
        nxt += period
        dt = nxt - time.monotonic_ns()
        if dt > 0:
            time.sleep(dt / 1e9)
        late[i] = time.monotonic_ns() - nxt
    return late


def stats(late_ns, period_ns):
    us = late_ns / 1000.0
    q = np.percentile(us, [50, 99, 99.9, 99.99])
    return {"samples": int(len(us)), "median_us": round(q[0], 1), "p99_us": round(q[1], 1),
            "p99_9_us": round(q[2], 1), "p99_99_us": round(q[3], 1),
            "max_us": round(float(us.max()), 1),
            "over_100us": int((us > 100).sum()), "over_500us": int((us > 500).sum()),
            "missed_period": int((late_ns > period_ns).sum())}


def kernel_facts():
    rel = platform.release()
    cfg = Path(f"/boot/config-{rel}")
    keys = ("CONFIG_PREEMPT_RT", "CONFIG_PREEMPT_DYNAMIC", "CONFIG_PREEMPT_VOLUNTARY",
            "CONFIG_PREEMPT", "CONFIG_HZ", "CONFIG_NO_HZ_FULL")
    conf = {}
    if cfg.exists():
        for line in cfg.read_text().splitlines():
            k = line.split("=")[0]
            if k in keys:
                conf[k] = line.split("=", 1)[1]
    cpu = next((l.split(":", 1)[1].strip() for l in open("/proc/cpuinfo")
                if l.startswith("model name")), "?")
    return {"kernel": rel, "version": platform.version(), "config": conf,
            "cpus": os.cpu_count(), "cpu": cpu,
            "rlimit_rtprio": resource.getrlimit(resource.RLIMIT_RTPRIO)[0],
            "loadavg_start": os.getloadavg()}


def main():
    BUILD.mkdir(exist_ok=True)
    RES.mkdir(exist_ok=True)
    exe = BUILD / "jitter"
    subprocess.run(["gcc", "-O2", "-Wall", "-o", str(exe), str(HERE / "linux" / "jitter.c")],
                   check=True)
    out = {"kernel": kernel_facts(), "rate_hz": RATE, "seconds": SECS, "runs": {}}
    series = {}
    runs = [("c_default_slack", [], 0), ("c_slack_1ns", ["1"], 0),
            ("c_slack_1ns_nice15", ["1"], 15)]
    for name, extra, nice in runs:
        f = BUILD / f"{name}.bin"
        args = ["nice", "-n", str(nice), str(exe), str(RATE), str(SECS), str(f)] + extra
        if name == "c_slack_1ns":
            args.append("fifo")                     # ask for SCHED_FIFO once, to record the answer
        p = subprocess.run(args, capture_output=True, text=True, check=True)
        late = np.fromfile(f, dtype=np.int64)
        out["runs"][name] = stats(late, 1e9 / RATE) | {"nice": nice, "log": p.stdout.strip().replace(str(HERE) + "/", "labs/ch30/")}
        series[name] = late
        print(name, out["runs"][name])
    late = loop_python(RATE, SECS)
    out["runs"]["python"] = stats(late, 1e9 / RATE) | {"nice": 0, "python": sys.version.split()[0]}
    series["python"] = late
    print("python", out["runs"]["python"])
    out["kernel"]["loadavg_end"] = os.getloadavg()
    (RES / "linux.json").write_text(json.dumps(out, indent=1))
    np.savez_compressed(RES / "linux_series.npz", **{k: v.astype(np.int32) for k, v in series.items()})


if __name__ == "__main__":
    main()

"""Lab 31.5: what a hardware-in-the-loop (HITL) link costs RD-2, before you build one.

    tools/sitl/venv/bin/python labs/ch31/hitl_lab.py          # a few seconds

In HITL the real flight controller runs its real firmware, but its sensors are replaced by
MAVLink messages from a simulator on a PC (HIL_SENSOR, HIL_GPS), and its motor outputs go
back to the PC (HIL_ACTUATOR_CONTROLS) instead of to ESCs. Two questions decide whether a
given link can do that:

1. Bandwidth. The byte size of each message is taken from pymavlink's own MAVLink 2
   definitions (packed with non-zero fields, because MAVLink 2 drops trailing zero bytes),
   then multiplied by the rates RD-2's loop needs.
2. Delay. Every millisecond the link adds sits inside RD-2's rate loop. Chapter 21's model
   of that loop (labs/ch21/ctl.py: plant, PID, gyro filter, 4.75 ms of sampling and ESC
   delay) gives the phase margin left for each link, with its own margins() function.

The link delays are estimates for the cases named (ASSUMED, see LINKS); change them to
your own measurements. Writes results/hitl.json.
"""
import json
import math
import sys
from pathlib import Path

import numpy as np
from pymavlink.dialects.v20 import common as MAVC

HERE = Path(__file__).resolve().parent
ROOT = HERE.parents[1]
sys.path.insert(0, str(ROOT / "labs" / "ch21"))
import ctl                                       # noqa: E402  Chapter 21's loop model

RES = HERE / "results"
RATE = 400.0                                     # Hz: RD-2's loop (ArduPilot default)
OVERHEAD = 12                                    # MAVLink 2 frame: 10 header + 2 CRC


def frame_bytes(name):
    """Bytes on the wire for one MAVLink 2 message, all fields non-zero."""
    cls = getattr(MAVC, f"MAVLink_{name.lower()}_message")
    n = dict(zip(cls.ordered_fieldnames, cls.array_lengths))    # wire order
    m = cls(*[[1] * n[f] if n[f] else 1 for f in cls.fieldnames])
    mav = MAVC.MAVLink(None, srcSystem=1, srcComponent=1)
    return len(m.pack(mav))


# (name, message, rate Hz, direction)
TRAFFIC = [("IMU, baro, magnetometer", "HIL_SENSOR", RATE, "PC to FC"),
           ("GNSS fix", "HIL_GPS", 10.0, "PC to FC"),
           ("motor outputs", "HIL_ACTUATOR_CONTROLS", RATE, "FC to PC")]

# link: bytes/s it carries, extra loop delay (s) = both directions + waiting for the
# simulator's next step (up to one 400 Hz step, 2.5 ms). USB: 2 ms for the two transfers;
# a busy Windows PC wakes its simulator on the 15.6 ms default timer tick. ASSUMED values,
# explained in the chapter (Section 31.6).
LINKS = [
    ("USB, quiet Linux PC", None, 0.0020 + 0.0025),
    ("UART 921,600 baud", 92160, None),
    ("USB, busy Windows PC", None, 0.0020 + 0.0156),
    ("UART 115,200 baud", 11520, None),
]


def main():
    RES.mkdir(exist_ok=True)
    msgs = []
    load = {"PC to FC": 0.0, "FC to PC": 0.0}
    for what, name, hz, way in TRAFFIC:
        b = frame_bytes(name)
        msgs.append(dict(what=what, message=name, bytes=b, rate_hz=hz, bytes_s=b * hz,
                         direction=way))
        load[way] += b * hz
    base = ctl.loop_delay()                       # 4.75 ms inside RD-2 already
    L, *_ = ctl.rate_loop()
    nominal = ctl.margins(L, base)
    rows = []
    sensor_b = msgs[0]["bytes"]
    act_b = msgs[2]["bytes"]
    for name, bps, extra in LINKS:
        r = dict(link=name, capacity_bytes_s=bps)
        if bps is not None:                        # a UART: serialising each frame
            worst = max(load.values())
            r["load_fraction"] = worst / bps
            ser = (sensor_b + act_b) / bps          # one frame each way
            extra = ser + 0.0025                    # + up to one 400 Hz simulator step
            r["serialise_ms"] = ser * 1000
        r["extra_ms"] = extra * 1000
        m = ctl.margins(L, base + extra)
        r["pm_deg"], r["delay_margin_ms"] = m["pm"], m["delay_margin"] * 1000
        r["fits"] = r.get("load_fraction", 0) < 0.5   # leave half the link spare
        rows.append(r)
        print(f"{name:24s} extra {r['extra_ms']:5.1f} ms  PM {m['pm']:5.1f} deg  "
              f"load {r.get('load_fraction', 0):.2f}")
    sweep = [dict(extra_ms=e, pm_deg=ctl.margins(L, base + e / 1000)["pm"])
             for e in np.arange(0, 70.1, 2.5)]
    out = dict(rate_hz=RATE, messages=msgs, load_bytes_s=load, base_delay_ms=base * 1000,
               nominal=dict(pm_deg=nominal["pm"], wc=nominal["wc"],
                            delay_margin_ms=nominal["delay_margin"] * 1000),
               links=rows, sweep=sweep)
    for m in msgs:
        print(f"  {m['message']:22s} {m['bytes']:3d} B x {m['rate_hz']:5.0f} Hz = "
              f"{m['bytes_s'] / 1000:6.1f} kB/s  {m['direction']}")
    print("nominal PM", round(nominal["pm"], 1), "delay margin",
          round(nominal["delay_margin"] * 1000, 1), "ms")
    (RES / "hitl.json").write_text(json.dumps(out, indent=1, default=float))


if __name__ == "__main__":
    main()

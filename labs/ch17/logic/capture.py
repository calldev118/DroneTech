"""Make logic-analyser captures of a receiver's output (Lab 17.1, part 1).

    python3 labs/ch17/logic/capture.py

Writes results/sbus_capture.vcd and results/crsf_capture.vcd: VCD (value
change dump) files, the format logic analysers export and PulseView opens
(File > Import > Value Change Dump). Each holds 60 ms of one receiver line,
made from the encoders in labs/ch17/proto, with the faults a real bench shows:

  SBUS (100,000 baud 8E2, inverted, a frame every 10 ms):
    frame 3: one bit flipped in byte 5     -> the UART's parity check sees it
    frame 4: two bits flipped in byte 9    -> parity cannot see it
    frame 5: the receiver sets "frame lost" in the flags byte
  CRSF (420,000 baud 8N1, a channel frame every 4 ms, link statistics after
  every fifth):
    frame 7: one bit flipped in byte 12    -> the CRC-8 catches it
    the receiver's clock is 0.9 % slow (bench crystals are never exact)

The true channel values are saved beside them (results/*_truth.json), so
la_decode.py can check every value it decodes.
"""
import json
import math
import sys
from pathlib import Path

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE.parent / "proto"))
sys.dont_write_bytecode = True
import rc                     # noqa: E402
import uart                   # noqa: E402

RES = HERE.parent / "results"


def sticks(t):
    """Pilot input at time t (s), in microseconds: a slow roll and pitch
    stir, throttle at hover, yaw still, switches."""
    roll = 1500 + 250 * math.sin(2 * math.pi * 2.0 * t)
    pitch = 1500 + 150 * math.cos(2 * math.pi * 2.0 * t)
    return [roll, pitch, 1420, 1500, 1900, 1000, 1500, 1500] + [1500] * 8


def write_vcd(path, name, edges, t_end):
    lines = ["$date Lab 17.1 $end", "$version labs/ch17/logic/capture.py $end",
             "$timescale 1 ns $end", "$scope module receiver $end",
             f"$var wire 1 ! {name} $end", "$upscope $end", "$enddefinitions $end"]
    last = None
    for t, v in edges:
        if v != last:
            lines.append(f"#{int(round(t * 1e9))}")
            lines.append(f"{v}!")
            last = v
    lines.append(f"#{int(round(t_end * 1e9))}")
    path.write_text("\n".join(lines) + "\n")


def make_sbus():
    edges, truth = [(0.0, 0)], []                 # inverted line idles low
    for k in range(6):
        t0 = 0.002 + 0.010 * k
        us = sticks(t0)
        ch = [rc.us_to_sbus(v) for v in us]
        flags = rc.FLAG_LOST if k == 5 else 0
        f = rc.sbus_frame(ch, flags)
        fault, hits = "", None
        if k == 3:
            fault, hits = "one bit flipped in byte 5", {5: [2]}
        if k == 4:
            fault, hits = "two bits flipped in byte 9", {9: [1, 6]}
        e, _ = uart.line_edges(f, 100000, "E", 2, invert=True, t0=t0, hits=hits)
        edges += e[1:]
        truth.append(dict(t=t0, ch=ch[:8], flags=flags, fault=fault))
    write_vcd(RES / "sbus_capture.vcd", "SBUS", edges, 0.062)
    (RES / "sbus_truth.json").write_text(json.dumps(truth, indent=1))
    return edges


def make_crsf():
    edges, truth = [(0.0, 1)], []
    t = 0.001
    for k in range(15):
        us = sticks(t)
        ch = [rc.us_to_crsf(v) for v in us]
        f = rc.crsf_rc(ch)
        fault, hits = "", None
        if k == 7:
            fault, hits = "one bit flipped in byte 12", {12: [4]}
        if k % 5 == 4:
            f += rc.crsf_link(lq=100 - k // 5, rssi1=58 + k // 5)
        e, _ = uart.line_edges(f, 420000, "N", 1, t0=t, baud_error=-0.009, hits=hits)
        edges += e[1:]
        truth.append(dict(t=t, ch=ch[:8], fault=fault, link=k % 5 == 4, bytes=f.hex()))
        t += 0.004
    write_vcd(RES / "crsf_capture.vcd", "CRSF", edges, 0.062)
    (RES / "crsf_truth.json").write_text(json.dumps(truth, indent=1))
    return edges


if __name__ == "__main__":
    RES.mkdir(exist_ok=True)
    a, b = make_sbus(), make_crsf()
    print(f"sbus_capture.vcd: {len(a)} edges; crsf_capture.vcd: {len(b)} edges (60 ms each)")

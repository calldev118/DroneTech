"""Decode receiver captures like a logic analyser (Lab 17.1, part 2).

    python3 labs/ch17/logic/la_decode.py            # the captures from capture.py
    python3 labs/ch17/logic/la_decode.py my.vcd crsf  # your own capture (VCD)

Three layers, as in PulseView's decoder stack:
  1. samples -> UART characters (start edge, read each bit at its middle,
     check parity and stop bits)                              proto/uart.py
  2. characters -> frames (SBUS: a 25-byte burst after a gap of 2 ms or more,
     as ArduPilot does; CRSF: sync byte, length, CRC-8)       proto/rc.py
  3. frames -> channel values in microseconds, compared with the truth file.

It also repeats the CRSF decode at several analyser sample rates, and with the
wrong baud rate, to show what a bench mistake looks like.
"""
import csv
import difflib
import json
import sys
from pathlib import Path

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE.parent / "proto"))
sys.dont_write_bytecode = True
import rc                     # noqa: E402
import uart                   # noqa: E402

RES = HERE.parent / "results"
RATE = 24e6                   # a 24 MS/s, 8-channel USB analyser (Figure 17.x)


def read_vcd(path):
    edges, t = [], 0.0
    scale = 1e-9
    for line in Path(path).read_text().splitlines():
        line = line.strip()
        if line.startswith("$timescale"):
            unit = line.split()[1:3]
            txt = "".join(unit).replace("$end", "")
            num = int("".join(c for c in txt if c.isdigit()) or 1)
            scale = num * {"s": 1, "ms": 1e-3, "us": 1e-6, "ns": 1e-9, "ps": 1e-12}[
                txt.lstrip("0123456789")]
        elif line.startswith("#"):
            t = int(line[1:]) * scale
        elif line[:1] in "01" and len(line) >= 2:
            edges.append((t, int(line[0])))
    return edges, t


def chars_of(path, baud, parity, stop, invert, rate=RATE):
    edges, t_end = read_vcd(path)
    x = uart.sample(edges, rate, t_end)
    return uart.decode(x, rate, baud, parity, stop, invert)


def sbus_frames(chars):
    """Group characters into frames: a new frame starts after a gap >= 2 ms."""
    frames, cur, last_t = [], [], None
    for c in chars:
        if last_t is not None and c["t"] - last_t >= 0.002:
            frames.append(cur)
            cur = []
        cur.append(c)
        last_t = c["t"]
    if cur:
        frames.append(cur)
    return frames


def lab_sbus():
    truth = json.loads((RES / "sbus_truth.json").read_text())
    chars = chars_of(RES / "sbus_capture.vcd", 100000, "E", 2, True)
    rows, notes = [], []
    for k, fr in enumerate(sbus_frames(chars)):
        data = bytes(c["value"] for c in fr)
        bad_par = [i for i, c in enumerate(fr) if not c["parity_ok"]]
        d = rc.sbus_decode(data)
        want = truth[k]["ch"]
        got = d["ch"][:8] if d else []
        wrong = [i + 1 for i, (g, w) in enumerate(zip(got, want)) if g != w]
        used = d is not None and not bad_par and not d["failsafe"]
        rows.append([k, f"{fr[0]['t'] * 1e3:.3f}", len(data), d["flags"] if d else "",
                     ";".join(map(str, bad_par)), ";".join(map(str, wrong)),
                     " ".join(f"{rc.sbus_us(v):.1f}" for v in got[:4]), int(used)])
        msg = f"SBUS frame {k} at {fr[0]['t'] * 1e3:6.2f} ms: {len(data)} bytes"
        if bad_par:
            msg += f", parity error in byte {bad_par} -> frame dropped"
        if wrong:
            msg += (f", the bad bit had changed channel {wrong}" if bad_par else
                    f", channels {wrong} WRONG but parity was fine")
            for i in wrong:
                msg += f" (ch{i}: {rc.sbus_us(got[i - 1]):.1f} us, true " \
                       f"{rc.sbus_us(want[i - 1]):.1f} us)"
        if d and d["lost"]:
            msg += ", receiver flagged 'frame lost'"
        notes.append(msg)
    write(RES / "sbus_decoded.csv", rows, ["frame", "t_ms", "bytes", "flags",
          "parity_errors_in_byte", "wrong_channels", "ch1_4_us", "used"])
    return notes


def lab_crsf(rate=RATE, baud=420000, write_csv=True):
    truth = json.loads((RES / "crsf_truth.json").read_text())
    chars = chars_of(RES / "crsf_capture.vcd", baud, "N", 1, False, rate)
    p = rc.CrsfParser()
    framing = sum(not c["framing_ok"] for c in chars)
    rows, k_rc, wrong_total, links = [], 0, 0, []
    stream = [c["value"] for c in chars]
    frames = p.feed(stream)
    rc_frames = [f for f in frames if f["type"] == "rc"]
    good_truth = [t for t in truth if not t["fault"]]
    for f, tr in zip(rc_frames, good_truth):
        wrong = sum(g != w for g, w in zip(f["ch"][:8], tr["ch"]))
        wrong_total += wrong
        rows.append([k_rc, f"{tr['t'] * 1e3:.1f}",
                     " ".join(f"{rc.crsf_us(v):.1f}" for v in f["ch"][:4]), wrong])
        k_rc += 1
    links = [f for f in frames if f["type"] == "link"]
    sent = bytes.fromhex("".join(t["bytes"] for t in truth))
    match = difflib.SequenceMatcher(None, sent, bytes(stream), autojunk=False)
    bytes_ok = sum(b.size for b in match.get_matching_blocks())
    if write_csv:
        write(RES / "crsf_decoded.csv", rows, ["rc_frame", "t_ms", "ch1_4_us", "wrong_values"])
    return dict(chars=len(chars), framing=framing, bytes_ok=bytes_ok, sent=len(sent), rc=len(rc_frames), links=len(links),
                crc_err=p.crc_err, wrong=wrong_total, last_link=links[-1] if links else None,
                expected_rc=len(good_truth))


def write(path, rows, header):
    with open(path, "w", newline="") as f:
        w = csv.writer(f)
        w.writerow(header)
        w.writerows(rows)


def main():
    out = ["Lab 17.1: receiver captures decoded (simulated captures, labs/ch17/logic)", ""]
    out += lab_sbus()
    c = lab_crsf()
    out += ["", f"CRSF at 24 MS/s, 420,000 baud: {c['chars']} characters, framing errors "
            f"{c['framing']}; {c['rc']} channel frames of {c['expected_rc']} good ones, "
            f"{c['links']} link-statistics frames, CRC errors {c['crc_err']}, "
            f"wrong channel values {c['wrong']}",
            f"  last link statistics: {c['last_link']}"]
    sweep = []
    for r in (0.5e6, 1e6, 2e6, 4e6, 24e6):
        s = lab_crsf(rate=r, write_csv=False)
        sweep.append([r / 1e6, round(r / 420000, 2), s["chars"], s["bytes_ok"], s["framing"],
                      s["rc"], s["crc_err"], s["wrong"]])
    write(RES / "la_rates.csv", sweep, ["MSps", "samples_per_bit", "chars", "bytes_right",
          "framing_errors", "rc_frames_ok", "crc_errors", "wrong_values"])
    out += ["", f"Analyser sample rate (CRSF 420 kbaud, {c['sent']} bytes sent): MS/s, samples "
            "per bit, characters, bytes right, framing errors, good frames, CRC errors, "
            "wrong values"]
    out += ["  " + "  ".join(str(v) for v in row) for row in sweep]
    for baud in (416666, 400000, 115200):
        s = lab_crsf(baud=baud, write_csv=False)
        out.append(f"Decoded at {baud:,} baud instead of 420,000: {s['chars']} chars, "
                   f"{s['bytes_ok']} bytes right, framing errors {s['framing']}, good frames "
                   f"{s['rc']}, CRC errors {s['crc_err']}")
    text = "\n".join(out) + "\n"
    (RES / "lab17_1.txt").write_text(text)
    print(text)


if __name__ == "__main__":
    if len(sys.argv) >= 3:
        proto = sys.argv[2].lower()
        if proto == "sbus":
            chars = chars_of(sys.argv[1], 100000, "E", 2, True)
            for fr in sbus_frames(chars):
                print(rc.sbus_decode(bytes(c["value"] for c in fr)))
        else:
            chars = chars_of(sys.argv[1], 420000, "N", 1, False)
            for f in rc.CrsfParser().feed([c["value"] for c in chars]):
                print(f)
    else:
        main()

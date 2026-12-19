"""UART bits, waveforms and a logic-analyser style decoder (Sections 17.1, 17.8).

A UART line idles high. Each character is: a start bit (0), the data bits
least significant first, an optional parity bit, and one or two stop bits (1).
SBUS is 100,000 baud, 8 data bits, even parity, 2 stop bits, and inverted;
CRSF is 416,666 (TBS) or 420,000 (ExpressLRS) baud, 8N1, not inverted.

    bits = char_bits(0x0F, parity="E", stop=2)
    edges = line_edges(data, baud=100000, parity="E", stop=2, invert=True)
    x = sample(edges, rate=24e6, t_end=...)        # what an analyser records
    chars = decode(x, rate=24e6, baud=100000, parity="E", stop=2, invert=True)
"""
import numpy as np


def char_bits(byte, data_bits=8, parity="N", stop=1):
    bits = [0] + [(byte >> i) & 1 for i in range(data_bits)]
    if parity in "EO":
        ones = sum(bits[1:])
        bits.append(ones & 1 if parity == "E" else (ones & 1) ^ 1)
    return bits + [1] * stop


def line_edges(data, baud, parity="N", stop=1, invert=False, t0=0.0, gap_bits=0,
               baud_error=0.0, hits=None):
    """Edges (time in s, level) of a UART line sending data, starting at t0.
    gap_bits of idle between characters; baud_error = fractional rate error
    of the sender (+0.01 = 1 % fast); hits = {character index: [data bit
    numbers]} flipped on the wire, after the sender worked out the parity
    (interference hitting the cable)."""
    tb = 1.0 / (baud * (1.0 + baud_error))
    t, level = t0, 1
    edges = [(0.0, 1 ^ invert)]
    for i, byte in enumerate(data):
        bits = char_bits(byte, 8, parity, stop)
        for k in (hits or {}).get(i, []):
            bits[1 + k] ^= 1
        for b in bits:
            if b != level:
                edges.append((t, b ^ invert))
                level = b
            t += tb
        t += gap_bits * tb
    return edges, t


def merge(*edge_lists):
    """Join several edge lists of the same line (frames at different times)."""
    out = []
    for e in edge_lists:
        out += e[1:] if out else e
    return sorted(out)


def sample(edges, rate, t_end, t_start=0.0):
    """Sample a line at `rate` samples per second, as a logic analyser does."""
    n = int((t_end - t_start) * rate)
    t = t_start + np.arange(n) / rate
    times = np.array([e[0] for e in edges])
    levels = np.array([e[1] for e in edges], dtype=np.uint8)
    idx = np.searchsorted(times, t, side="right") - 1
    return levels[np.clip(idx, 0, None)]


def decode(x, rate, baud, parity="N", stop=1, invert=False, t_start=0.0):
    """Decode a sampled UART line like an analyser's UART decoder: find the
    falling edge of a start bit, then read every bit at its middle. Returns a
    list of dicts: time of the start edge, value, parity_ok, framing_ok."""
    x = np.asarray(x, dtype=np.uint8) ^ (1 if invert else 0)
    spb = rate / baud                                   # samples per bit
    nbits = 1 + 8 + (1 if parity in "EO" else 0) + stop
    falls = np.flatnonzero((x[:-1] == 1) & (x[1:] == 0)) + 1
    out, busy_until = [], -1
    for f in falls:
        if f < busy_until:
            continue
        mid = [int(f + (k + 0.5) * spb) for k in range(nbits)]
        if mid[-1] >= len(x):
            break
        bits = [int(x[m]) for m in mid]
        if bits[0] != 0:                               # a glitch, not a start bit
            continue
        value = sum(b << i for i, b in enumerate(bits[1:9]))
        par_ok = True
        if parity in "EO":
            want = sum(bits[1:9]) & 1 if parity == "E" else (sum(bits[1:9]) & 1) ^ 1
            par_ok = bits[9] == want
        frame_ok = all(bits[-stop:])
        out.append(dict(t=t_start + f / rate, value=value, parity_ok=par_ok,
                        framing_ok=frame_ok))
        busy_until = int(f + (nbits - 0.5) * spb)
    return out


def max_baud_error(bits_per_char=10, sample_at=0.5):
    """How far apart two UART clocks may be: the last bit (stop) is read at
    (bits - 0.5) bit times after the start edge; it must stay inside its bit.
    The error budget of half a bit is shared by both ends."""
    return sample_at / (bits_per_char - 0.5)


if __name__ == "__main__":
    edges, t_end = line_edges(b"\x0F\x55", 100000, "E", 2, invert=True, t0=20e-6)
    x = sample(edges, 24e6, t_end + 50e-6)
    got = decode(x, 24e6, 100000, "E", 2, invert=True)
    assert [g["value"] for g in got] == [0x0F, 0x55] and all(g["parity_ok"] for g in got)
    print("uart.py ok; 8N1 tolerance %.1f %% total, 8E2 %.1f %%"
          % (100 * max_baud_error(10), 100 * max_baud_error(12)))

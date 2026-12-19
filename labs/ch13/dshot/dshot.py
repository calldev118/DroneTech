"""DShot, bit by bit (Section 13.7). Follows ArduPilot's and Betaflight's code.

1. A DShot frame: 11-bit value (48-2047 throttle, 1-47 commands), 1 telemetry bit, 4-bit CRC.
2. The waveform: bit period and high times at DShot150/300/600/1200.
3. Bidirectional DShot: the inverted CRC; the ESC's eRPM reply as a period e,m code, its CRC,
   the GCR 5-bit code and the 21 transitions on the wire; decoded back to rpm.
4. What the rpm is for: RD-2's motor and propeller frequencies for the harmonic notch.
Run: python3 labs/ch13/dshot/dshot.py   (writes results/dshot_wave.csv)
"""
import csv
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
import motor as M  # noqa: E402

# GCR: 4-bit nibble -> 5-bit code with no more than two zeros in a row (Betaflight, ArduPilot)
GCR = [0x19, 0x1B, 0x12, 0x13, 0x1D, 0x15, 0x16, 0x17,
       0x1A, 0x09, 0x0A, 0x0B, 0x1E, 0x0D, 0x0E, 0x0F]
UNGCR = {code: nib for nib, code in enumerate(GCR)}


def frame(value, telem=False, bidir=False):
    """16-bit DShot packet: value (11 bits) << 5 | telemetry << 4 | CRC (as ArduPilot builds it)."""
    packet = (value << 1) | (1 if telem else 0)
    csum = (packet ^ (packet >> 4) ^ (packet >> 8)) & 0xF
    if bidir:
        csum = ~csum & 0xF                      # inverted CRC tells the ESC to answer
    return (packet << 4) | csum


def throttle_value(fraction):
    """0..1 throttle to the DShot value 48..2047 (0 = motor stop)."""
    return 48 + round(fraction * 1999)


def bits(word, n=16):
    return [(word >> (n - 1 - k)) & 1 for k in range(n)]


def waveform(word, rate_kbit=600, inverted=False, step_ns=10):
    """Line level against time for one frame: a '1' is high for 3/4 of the bit, a '0' for 3/8."""
    t_bit = 1e6 / rate_kbit                      # ns
    pts = []
    for b in bits(word):
        t_hi = t_bit * (0.75 if b else 0.375)
        for k in range(int(t_bit / step_ns)):
            level = 1 if k * step_ns < t_hi else 0
            pts.append(1 - level if inverted else level)
    return pts, t_bit


def erpm_reply(erpm):
    """The ESC's 16-bit telemetry word for an eRPM: period in us as e (3 bits), m (9 bits), CRC."""
    period = round(60e6 / erpm) if erpm > 0 else 65408
    e = 0
    while period > 511:
        period >>= 1
        e += 1
    word12 = (e << 9) | period
    csum = (word12 ^ (word12 >> 4) ^ (word12 >> 8)) & 0xF
    return (word12 << 4) | (~csum & 0xF)


def gcr_encode(word16):
    """16 bits -> 20-bit GCR -> 21 line bits (a 1 toggles the line, a 0 keeps it)."""
    g = 0
    for k in range(4):
        g = (g << 5) | GCR[(word16 >> (12 - 4 * k)) & 0xF]
    line, level = [0], 0
    for b in bits(g, 20):
        level ^= b
        line.append(level)
    return g, line


def gcr_decode(line):
    g = 0
    for a, b in zip(line, line[1:]):
        g = (g << 1) | (a ^ b)
    word = 0
    for k in range(4):
        word = (word << 4) | UNGCR[(g >> (15 - 5 * k)) & 0x1F]
    csum = word ^ (word >> 8)
    csum ^= csum >> 4
    if csum & 0xF != 0xF:
        raise ValueError("CRC")
    word12 = word >> 4
    e, m = word12 >> 9, word12 & 0x1FF
    period = m << e
    return 60e6 / period


def main():
    M.RESULTS.mkdir(exist_ok=True)
    rpm_h = M.rd2_hover()[0]
    duty_h = 0.525                                    # Section 13.3, hover
    val = throttle_value(duty_h)
    for bidir in (False, True):
        w = frame(val, bidir=bidir)
        print(f"1. throttle {duty_h:.3f} -> value {val} -> frame 0x{w:04X} = "
              f"{''.join(map(str, bits(w)))} ({'bidirectional, CRC inverted' if bidir else 'normal'})")
    print(f"   value {val} = {val:011b}, telemetry 0, CRC {frame(val) & 0xF:04b}")
    print("   commands: 0 stop, 1-5 beeps, 6 ESC info, 7/8 spin direction, 9/10 3D off/on, "
          "12 save, 13/14 extended telemetry on/off, 20/21 normal/reversed")
    print("\n2. rate   bit (us)  '1' high  '0' high  frame (us)  max frames/s")
    for r in (150, 300, 600, 1200):
        tb = 1e3 / r
        print(f"   {r:5d} {tb:9.3f} {0.75*tb:9.3f} {0.375*tb:9.3f} {16*tb:10.2f} {1e6/(16*tb+2):12,.0f}")

    pp = 6
    erpm = rpm_h * pp
    rep = erpm_reply(erpm)
    g, line = gcr_encode(rep)
    back = gcr_decode(line)
    e, m = rep >> 13, (rep >> 4) & 0x1FF
    print(f"\n3. hover {rpm_h:.0f} rpm x {pp} pole pairs = {erpm:,.0f} eRPM; period {60e6/erpm:.0f} us "
          f"-> e={e}, m={m} ({m}<<{e} = {m<<e} us)")
    print(f"   reply word 0x{rep:04X}, GCR 0x{g:05X} = {''.join(map(str, bits(g, 20)))}")
    print(f"   21 line bits {''.join(map(str, line))} -> decoded {back:,.0f} eRPM = {back/pp:.0f} rpm")
    step = 60e6 / ((m << e) - (1 << e)) / pp - back / pp
    print(f"   resolution at hover: one count of m is {1<<e} us -> {step:.1f} rpm")
    print(f"   wrong pole count (14, the default) would report {back/7:.0f} rpm "
          f"({(back/7)/(back/6)*100-100:+.0f} %)")

    f_rot = rpm_h / 60
    print(f"\n4. rotation {f_rot:.1f} Hz; blade passing (2 blades) {2*f_rot:.1f} Hz; harmonics "
          f"{', '.join(f'{k*f_rot:.0f}' for k in (2, 3, 4))} Hz; electrical {f_rot*pp:.0f} Hz")
    f_full = M.system_point(M.Motor.mn2212(780), 0.86)["rpm"] / 60
    print(f"   at the 40 A cap ({f_full*60:.0f} rpm): rotation {f_full:.1f} Hz, blade passing "
          f"{2*f_full:.1f} Hz")

    # waveform data for the figure: one normal DShot600 frame of the hover value
    pts, tb = waveform(frame(val), 600)
    with open(M.RESULTS / "dshot_wave.csv", "w", newline="") as f:
        wr = csv.writer(f)
        wr.writerow(["t_us", "level"])
        for k, lv in enumerate(pts):
            wr.writerow([f"{k*0.01:.3f}", lv])
    with open(M.RESULTS / "dshot_bits.csv", "w", newline="") as f:
        wr = csv.writer(f)
        wr.writerow(["what", "bits"])
        wr.writerow(["frame", "".join(map(str, bits(frame(val))))])
        wr.writerow(["frame_bidir", "".join(map(str, bits(frame(val, bidir=True))))])
        wr.writerow(["reply16", "".join(map(str, bits(rep)))])
        wr.writerow(["gcr20", "".join(map(str, bits(g, 20)))])
        wr.writerow(["line21", "".join(map(str, line))])
        wr.writerow(["value", str(val)])
        wr.writerow(["erpm", f"{erpm:.0f}"])


if __name__ == "__main__":
    main()

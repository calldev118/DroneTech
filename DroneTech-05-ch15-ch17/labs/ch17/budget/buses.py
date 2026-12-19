"""Bus timing budgets for RD-1 and RD-2 (Sections 17.1-17.4; Worked examples).

    python3 labs/ch17/budget/buses.py      -> results/bus_budget.txt

Every number in the chapter's worked examples on bus time comes from here:
UART frame times, an I2C compass read, I2C pull-up limits, an SPI IMU read,
and the load on a 1 Mbit/s CAN bus carrying DroneCAN.
"""
import random
import sys
from pathlib import Path

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE.parent / "proto"))
sys.dont_write_bytecode = True
import can  # noqa: E402

out = []


def say(s=""):
    out.append(s)
    print(s)


# ------------------------------------------------------------------ UART
say("UART frame times (bits per character: 8N1 = 10, 8E2 = 12)")
for name, nbytes, bits, baud, period_ms in (
        ("CRSF channels (ELRS)", 26, 10, 420000, 4.0),
        ("CRSF channels (TBS)", 26, 10, 416666, 4.0),
        ("SBUS", 25, 12, 100000, 7.0),
        ("iBUS", 32, 10, 115200, 7.0),
        ("MAVLink 2 ATTITUDE", 40, 10, 57600, 100.0),
        ("UBX NAV-PVT", 100, 10, 115200, 100.0),
        ("NMEA GGA (75 chars)", 75, 10, 9600, 1000.0)):
    t_us = nbytes * bits / baud * 1e6
    say(f"  {name:22s} {nbytes:3d} B at {baud:>7,} baud: {t_us:8.1f} us "
        f"({100 * t_us / (period_ms * 1000):5.1f} % of a {period_ms:g} ms period)")
say(f"  one 8N1 character at 420,000 baud: {10 / 420000 * 1e6:.2f} us "
    "(time the receive interrupt has before an overrun on an F4 without FIFO)")

# ------------------------------------------------------------------ I2C
say()
say("I2C register read (START, address+W, register, repeated START, address+R, N bytes, STOP)")


def i2c_bits(n):
    return 1 + 9 + 9 + 1 + 9 + 9 * n + 1


for n, what in ((6, "compass, 3 axes x 16 bit"), (3, "barometer pressure (24 bit)")):
    b = i2c_bits(n)
    say(f"  {what:30s}: {b} bit times = {b / 100e3 * 1e6:6.0f} us at 100 kHz, "
        f"{b / 400e3 * 1e6:5.0f} us at 400 kHz, {b / 1e6 * 1e6:4.0f} us at 1 MHz")
b6 = i2c_bits(6)
say(f"  compass at 100 Hz on a 400 kHz bus: {100 * b6 / 400e3 * 100:.1f} % of the bus; "
    f"at 1 kHz it would be {1000 * b6 / 400e3 * 100:.0f} %")

say()
say("I2C pull-ups (NXP UM10204): rise time 30-70 % t_r = 0.8473 R C;")
say("  Fast mode: t_r <= 300 ns, bus capacitance <= 400 pF, VOL 0.4 V at 3 mA")
VDD = 3.3
r_min = (VDD - 0.4) / 3e-3
say(f"  R_min = (3.3 - 0.4) V / 3 mA = {r_min:.0f} ohm")
for cb in (50e-12, 100e-12, 200e-12, 400e-12):
    r_max = 300e-9 / (0.8473 * cb)
    line = f"  C_bus {cb * 1e12:3.0f} pF: R_max = {r_max:6.0f} ohm;"
    for r in (1500, 4700, 10000):
        tr = 0.8473 * r * cb
        line += f"  {r / 1000:g} k -> t_r {tr * 1e9:4.0f} ns{' (too slow)' if tr > 300e-9 else ''}"
    say(line)

# ------------------------------------------------------------------ SPI
say()
say("SPI IMU read: 1 address byte + 14 data bytes (ICM-42688-P, Chapter 15)")
for f in (1e6, 10.5e6, 24e6):
    t = 15 * 8 / f * 1e6
    say(f"  SCK {f / 1e6:5.1f} MHz: {t:6.2f} us of clocking"
        f"{'  (the 11.43 us of Chapter 15)' if f == 10.5e6 else ''}")
say(f"  the same 15 bytes over I2C at 400 kHz: {(1 + 9 + 9 + 1 + 9 + 9 * 14 + 1) / 400e3 * 1e6:.0f} us")

# ------------------------------------------------------------------ CAN
say()
say("CAN frame lengths (bits on the wire, stuffing counted on random data, 10,000 frames)")
rng = random.Random(7)


def avg_len(nbytes, extended=True, n=10000):
    tot = 0
    for _ in range(n):
        ident = rng.getrandbits(29 if extended else 11)
        tot += can.frame_length(ident, bytes(rng.getrandbits(8) for _ in range(nbytes)),
                                extended)[0]
    return tot / n


L8 = avg_len(8)
say(f"  extended, 8 data bytes: average {L8:.1f} bits; worst case "
    f"{can.worst_case_length(8, True)[0]}; no stuffing {can.worst_case_length(8, True)[1]}")
say(f"  standard, 8 data bytes: average {avg_len(8, False):.1f} bits; worst case "
    f"{can.worst_case_length(8)[0]}")
say(f"  1 Mbit/s: an 8-byte extended frame takes {L8:.0f} us; payload efficiency "
    f"{7 * 8 / L8 * 100:.0f} % (DroneCAN uses 7 of the 8 bytes for data)")

say()
say("DroneCAN bus load at 1 Mbit/s (frame counts from the dronecan library)")
# (message, frames per transfer, last-frame data bytes, transfers per second)
traffic = [("esc.RawCommand, 4 ESCs, 400 Hz", 1, 8, 400),
           ("esc.Status, 4 ESCs x 50 Hz", 3, 3, 200),
           ("gnss.Fix2, 10 Hz", 8, 3, 10),
           ("ahrs.MagneticFieldStrength2, 50 Hz", 1, 8, 50),
           ("air_data.StaticPressure, 50 Hz", 1, 7, 50),
           ("protocol.NodeStatus, 6 nodes x 1 Hz", 1, 8, 6)]
total = 0
for name, nf, last, rate in traffic:
    bits = (nf - 1) * L8 + avg_len(last, n=2000)
    load = bits * rate
    total += load
    say(f"  {name:38s} {nf} frame(s) {bits:6.0f} bits x {rate:3d}/s = {load / 1e3:6.1f} kbit/s")
say(f"  total {total / 1e3:.1f} kbit/s = {total / 1e6 * 100:.1f} % of 1 Mbit/s "
    f"(keep below about 50 % so that low-priority frames still get through)")
say(f"  the same ESC commands for 8 ESCs need 3 frames: "
    f"{(2 * L8 + avg_len(4, n=2000)) * 400 / 1e3:.0f} kbit/s at 400 Hz")

(HERE.parent / "results" / "bus_budget.txt").write_text("\n".join(out) + "\n")

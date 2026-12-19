"""Eight decades of drone brains: the chips, side by side (Chapter 15, Sections 15.2 and 15.8).

    python3 labs/ch15/mcus/compare.py      (run mcus/bench/run_bench.py first for the last table)

Speeds are the makers' Dhrystone figures (DMIPS) where they publish one, and
for old 8-bit parts the classic instruction rate (MIPS); both are rough, and
only good for the order of magnitude. Writes results/mcus.csv.
"""
import csv
import sys
from pathlib import Path

sys.dont_write_bytecode = True
RES = Path(__file__).resolve().parents[1] / "results"

CHIPS = [  # name, year, bits/core, MHz, flash KB, RAM KB, FPU, speed (DMIPS or MIPS), a drone use
    ("Intel 8085", 1976, "8-bit", 3, 0, 0, "none", 0.37, "college lab kits (MPMC)"),
    ("Intel 8051", 1980, "8-bit", 12, 4, 0.125, "none", 1.0, "college lab kits; toys"),
    ("ATmega328P", 2009, "8-bit AVR", 16, 32, 2, "none", 16, "MultiWii on an Arduino Pro Mini (2010)"),
    ("ATmega2560", 2005, "8-bit AVR", 16, 256, 8, "none", 16, "ArduPilot APM 2.x (2012)"),
    ("STM32F103", 2007, "Cortex-M3", 72, 128, 20, "none", 90, "Naze32, early Cleanflight (2013)"),
    ("STM32F427", 2013, "Cortex-M4F", 180, 2048, 256, "single", 225, "Pixhawk 1 (2013)"),
    ("STM32F405", 2011, "Cortex-M4F", 168, 1024, 192, "single", 210, "Betaflight F4 boards; RD-1"),
    ("STM32F722", 2016, "Cortex-M7", 216, 512, 256, "single", 462, "Betaflight F7 boards"),
    ("STM32H743", 2017, "Cortex-M7", 480, 2048, 1024, "double", 1027, "Pixhawk 6C, Cube Orange; RD-2"),
    ("RP2040", 2021, "2 x Cortex-M0+", 133, 0, 264, "none", 126, "hobby boards; PIO for LEDs, DShot"),
    ("ESP32-S3", 2021, "2 x Xtensa LX7", 240, 0, 512, "single", 600, "ESP-Drone; Wi-Fi telemetry"),
]


def main():
    RES.mkdir(exist_ok=True)
    print(f"{'chip':11s} {'year':4s} {'core':15s} {'MHz':>4s} {'flash KB':>9s} {'RAM KB':>7s} "
          f"{'FPU':7s} {'DMIPS':>6s}  drone use")
    with open(RES / "mcus.csv", "w") as f:
        f.write("chip,year,core,mhz,flash_kb,ram_kb,fpu,dmips,use\n")
        for c in CHIPS:
            name, year, core, mhz, fl, ram, fpu, d, use = c
            fl_s = "ext." if fl == 0 and year > 2000 else f"{fl:g}"
            print(f"{name:11s} {year:4d} {core:15s} {mhz:4d} {fl_s:>9s} {ram:7g} {fpu:7s} {d:6g}  {use}")
            f.write(f"{name},{year},\"{core}\",{mhz},{fl},{ram},{fpu},{d},\"{use}\"\n")
    print("  (RP2040 and ESP32-S3 run from external flash chips; 'ext.')")
    bench = RES / "fpu_bench.csv"
    if bench.exists():
        print("\nOne attitude-update step (mcus/bench): instructions, and time at each chip's clock")
        mhz = {"RP2040": 133, "STM32F4 built without FPU": 168, "STM32F405": 168, "STM32H743": 480}
        for r in csv.DictReader(open(bench)):
            n = float(r["instr_per_step"])
            m = mhz.get(r["example"], 168)
            print(f"  {r['variant']:24s} {n:7.0f} instr  ~{n / m:6.2f} us at {m} MHz "
                  f"(x{float(r['ratio_to_m4f_float']):.0f})")
    print("wrote results/mcus.csv")


if __name__ == "__main__":
    main()

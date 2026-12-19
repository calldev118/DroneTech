"""Parameters and logs: how long will the flash last, how fast must it be
(Section 16.7).

    python3 labs/ch16/params/storage.py

1. Parameter storage on the STM32F405's own flash, as RD-1 will use it: two
   16 KB sectors (2 and 3, as ArduPilot's MatekF405 board does), 16-byte sector
   header, 8-byte records (Lab 16.2's param_store.c). Flash endurance:
   10,000 erase cycles per sector (STM32F405 datasheet, minimum).
2. Log bandwidth: what RD-1 wants to record, against a 16 MB SPI NOR flash
   chip and a microSD card. The message sizes are this chapter's plan; the
   flash-chip times are typical figures for a W25Q128-class part (check the
   datasheet of the chip you buy).
Writes results/storage.csv.
"""
import csv
from pathlib import Path

RES = Path(__file__).resolve().parents[1] / "results"
SECTOR = 16 * 1024
HEADER, RECORD = 16, 8
ENDURANCE = 10_000


def endurance(n_keys):
    slots = (SECTOR - HEADER) // RECORD               # 2,046 records a sector
    saves_per_erase = slots - n_keys                  # free slots after compaction
    # the two sectors take turns, so each is erased once per 2 fills
    total = 2 * saves_per_erase * ENDURANCE
    return slots, saves_per_erase, total


LOG = [  # message, rate Hz, bytes (header 3 + timestamp 8 + payload)
    ("IMU (gyro, accel)", 1000, 3 + 8 + 24),
    ("rate loop (setpoint, output)", 1000, 3 + 8 + 36),
    ("motor commands", 1000, 3 + 8 + 8),
    ("attitude", 250, 3 + 8 + 24),
    ("barometer", 50, 3 + 8 + 8),
    ("GNSS", 10, 3 + 8 + 40),
    ("battery", 10, 3 + 8 + 16),
    ("RC input", 50, 3 + 8 + 16),
]


def main():
    rows = []
    print("Parameter storage, two 16 KB sectors, 10,000 erases each")
    for n in (50, 300, 1000):
        slots, spe, total = endurance(n)
        print(f"  {n:5d} parameters: {spe:5d} saves between erases, "
              f"{total / 1e6:6.1f} million saves before wear-out")
        rows.append(("params", n, spe, total))
    print(f"  naive (erase on every save): {ENDURANCE:,} saves")
    rate = sum(hz * b for _, hz, b in LOG)
    print(f"\nLog: {rate / 1000:.1f} kB/s")
    for name, hz, b in LOG:
        print(f"  {name:30s}{hz:6d} Hz x {b:3d} B = {hz * b / 1000:6.2f} kB/s")
    chip = 16 * 1024 * 1024
    minutes = chip / rate / 60
    page_us = 700                                      # page program, typical
    busy = rate / 256 * page_us / 1e6                  # fraction of time programming
    print(f"  16 MB SPI flash: full after {minutes:.1f} min of flight; programming "
          f"keeps it busy {busy * 100:.0f} % of the time (0.7 ms per 256-byte page)")
    print(f"  32 GB microSD: {32e9 / rate / 3600:,.0f} hours")
    rows += [("log_rate_Bps", rate, "", ""), ("spi_flash_minutes", f"{minutes:.1f}", "", ""),
             ("spi_flash_busy_pct", f"{busy * 100:.0f}", "", "")]
    with open(RES / "storage.csv", "w", newline="") as f:
        w = csv.writer(f)
        w.writerow(["item", "value", "saves_per_erase", "total_saves"])
        w.writerows(rows)


if __name__ == "__main__":
    main()

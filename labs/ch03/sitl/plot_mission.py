"""plot_mission.py - draw the flight log written by fly_mission.py (Lab 3.1).
Run:  python3 plot_mission.py flight_log.csv     -> mission_plot.png
"""
import csv
import sys

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt

path = sys.argv[1] if len(sys.argv) > 1 else "flight_log.csv"
rows = list(csv.DictReader(open(path)))
t = [float(r["t_s"]) for r in rows]
n = [float(r["north_m"]) for r in rows]
e = [float(r["east_m"]) for r in rows]
alt = [float(r["alt_m"]) for r in rows]
spd = [float(r["speed_ms"]) for r in rows]

fig, (a1, a2) = plt.subplots(1, 2, figsize=(11, 4.5))
a1.plot(e, n, "-")
a1.plot([0, 0, -50, -50, 0], [0, 100, 100, 0, 0], "k--", lw=0.8, label="planned")
a1.set_xlabel("East (m)"); a1.set_ylabel("North (m)"); a1.set_aspect("equal"); a1.legend()
a1.set_title("Ground track")
a2.plot(t, alt, label="height (m)")
a2.plot(t, spd, label="ground speed (m/s)")
a2.set_xlabel("Time since start (s)"); a2.legend(); a2.grid(alpha=0.3)
a2.set_title(f"Flight: {t[-1]:.0f} s")
fig.tight_layout()
fig.savefig("mission_plot.png", dpi=150)
print("saved mission_plot.png")

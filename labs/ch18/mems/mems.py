"""How small are the motions inside a MEMS IMU? (Chapter 18, Worked examples 18.1, 18.2)

  python3 labs/ch18/mems/mems.py

Illustrative structure numbers (ASSUMED, typical of published MEMS designs,
not of any one chip): they show orders of magnitude.
"""
import math
import sys
from pathlib import Path

LAB = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(LAB))
import sensors as S   # noqa: E402

KB = 1.380649e-23


def accelerometer(f0=5000.0, gap=2e-6, m=1e-8, q=1.0, temp=300.0):
    w0 = 2 * math.pi * f0
    x1g = S.G0 / w0 ** 2                          # displacement for 1 g
    rel_c = x1g / gap                             # parallel-plate: dC/C = x/d
    brown = math.sqrt(4 * KB * temp * w0 / (m * q))   # Brownian noise, m/s^2/sqrt(Hz)
    return dict(x1g_nm=x1g * 1e9, dC_pct=rel_c * 100, brown_ug=brown / S.G0 * 1e6,
                k=m * w0 ** 2)


def gyroscope(f_drive=25000.0, amp=10e-6, rate_dps=1.0, f_sense_split=500.0):
    v = 2 * math.pi * f_drive * amp               # peak drive velocity
    omega = math.radians(rate_dps)
    ac = 2 * omega * v                            # Coriolis acceleration (peak)
    # sense mode 500 Hz above the drive: response ~ ac / (ws^2 - wd^2)
    ws = 2 * math.pi * (f_drive + f_sense_split)
    wd = 2 * math.pi * f_drive
    xs = ac / (ws ** 2 - wd ** 2)
    return dict(v=v, ac=ac, ac_mg=ac / S.G0 * 1e3, xs_pm=xs * 1e12)


if __name__ == "__main__":
    a = accelerometer()
    g = gyroscope()
    lines = [
        "Accelerometer (resonance 5 kHz, gap 2 um, proof mass 10 ug, assumed):",
        f"  displacement at 1 g {a['x1g_nm']:.2f} nm; capacitance change {a['dC_pct']:.3f} %;"
        f" spring {a['k']:.2f} N/m",
        f"  Brownian noise floor {a['brown_ug']:.2f} ug/sqrt(Hz) "
        f"(ICM-42688-P total: {S.ICM42688['accel_nd_ug']:.0f})",
        "Gyroscope (drive 25 kHz, 10 um amplitude, sense mode 500 Hz higher, assumed):",
        f"  drive velocity {g['v']:.2f} m/s; Coriolis at 1 deg/s {g['ac']:.4f} m/s^2 "
        f"({g['ac_mg']:.2f} mg); sense motion {g['xs_pm']:.1f} pm",
        f"  at 2000 deg/s: {g['xs_pm'] * 2000 / 1000:.1f} nm",
    ]
    txt = "\n".join(lines)
    (LAB / "results" / "mems.txt").write_text(txt + "\n")
    print(txt)

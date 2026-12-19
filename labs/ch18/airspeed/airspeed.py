"""Airspeed from a differential pressure sensor (Chapter 18, Worked example 18.12).

  python3 labs/ch18/airspeed/airspeed.py

TE MS4525DO-001PD (+-1 psi), output type A: counts 1638..14746 for -1..+1 psi,
the conversion ArduPilot uses (AP_Airspeed_MS4525.cpp).  RD-3 cruises at
16 m/s and stalls at 9.64 m/s IAS (Chapters 6 and 8).
ArduPilot computes airspeed = sqrt(pressure * ARSPD_RATIO), default ratio 2.
"""
import math
import sys
from pathlib import Path

LAB = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(LAB))
import sensors as S   # noqa: E402

RES = LAB / "results"
RHO0 = 1.225


def counts_to_pa(c, cfg=S.MS4525):
    pmax = cfg["psi_range"]
    psi = (c - cfg["counts_min"]) * (2 * pmax) / (cfg["counts_max"] - cfg["counts_min"]) - pmax
    return psi * S.PSI_TO_PA


def main():
    RES.mkdir(exist_ok=True)
    cfg = S.MS4525
    pa_per_count = counts_to_pa(cfg["counts_min"] + 1) - counts_to_pa(cfg["counts_min"])
    span = 2 * cfg["psi_range"] * S.PSI_TO_PA
    teb = cfg["total_error_band_pct_span"] / 100 * span
    lines = [f"MS4525DO-001PD: span {span:.0f} Pa over {cfg['counts_max'] - cfg['counts_min']} "
             f"counts = {pa_per_count:.3f} Pa per count; total error band +-{teb:.0f} Pa"]
    for v in (3.0, 5.0, 9.64, 16.0, 25.0):
        q = 0.5 * RHO0 * v * v
        dv = pa_per_count / (RHO0 * v)
        lines.append(f"  {v:5.2f} m/s: q {q:6.1f} Pa = {q / pa_per_count:5.0f} counts; "
                     f"one count = {dv:.3f} m/s")
    q16 = 0.5 * RHO0 * 16 ** 2
    for err in (teb, -teb, 5.0, -5.0):
        v = math.sqrt(max(q16 + err, 0) * 2 / RHO0)
        lines.append(f"  16 m/s with an offset of {err:+6.1f} Pa reads {v:5.2f} m/s")
    lines.append(f"  ideal ratio 2/rho0 = {2 / RHO0:.4f}; with ARSPD_RATIO 2 the reading is "
                 f"{math.sqrt(2 / (2 / RHO0)) * 100 - 100:.1f} % higher for the same pressure")
    txt = "\n".join(lines)
    (RES / "airspeed.txt").write_text(txt + "\n")
    print(txt)


if __name__ == "__main__":
    main()

"""Lab 43.4: verification and environmental testing in numbers.

Part 1, RD-2's environmental test plan: each Indian environment, the level RD-2
must survive (from its requirements), and the test method that checks it (IEC
60068-2 parts, which BIS adopts as IS/IEC 60068, and MIL-STD-810H methods).

Part 2, random vibration. A test profile is a power spectral density (PSD) in
g^2/Hz against frequency, made of flat and sloped segments. The overall level is
the square root of the area under it (Grms), integrated exactly segment by
segment. NASA's GEVS component qualification profile (20-2,000 Hz) is checked
against its published 14.1 Grms. Miles' equation then gives the response of a
part on a spring (RD-2's flight controller on its isolator, an arm's first mode).

Part 3, accelerated tests: the Arrhenius factor for a hot soak and the
Coffin-Manson factor for temperature cycling (activation energy and exponent
ASSUMED, typical values).

Part 4, reliability demonstration. Test hours to show an MTBF at a confidence
with r failures allowed (chi-square); the chance a product passes a zero-failure
test (its operating characteristic); flights to show a success probability; and a
Weibull zero-failure test (Weibayes) using Chapter 41's shape 3.76.

    tools/venv/bin/python labs/ch43/envtest.py

Writes results/envtest.json.
"""
import json
import math
from pathlib import Path

import numpy as np
from scipy.stats import chi2

HERE = Path(__file__).resolve().parent
RES = HERE / "results"

# environment, RD-2 level, IEC 60068-2 part, MIL-STD-810H method, requirement
PLAN = [
    ("High temperature, operating", "45 C air, sun on the pod (rated 50 C)",
     "-2-2 Dry heat", "501.7", "R225, R266"),
    ("Low temperature", "Leh in winter: -10 C, packs warmed above 5 C",
     "-2-1 Cold", "502.7", "R71"),
    ("Altitude", "3,500 m (Leh): air density 0.766 kg/m3", "-2-13 Low air "
     "pressure", "500.6", "R71"),
    ("Damp heat (monsoon)", "40 C, 93 % RH, condensation", "-2-30 Damp heat, "
     "cyclic", "507.6", "R45"),
    ("Rain", "light drizzle only: bay to IP43", "IEC 60529 (IP code)",
     "506.6", "R45"),
    ("Dust", "dusty fields: IP4X keeps out only > 1 mm; dust (IP5X) not yet "
     "required", "-2-68 Dust and sand", "510.7", "R45"),
    ("Vibration (flight)", "VIBE < 30 m/s2, isolator at about 30 Hz",
     "-2-64 Random vibration", "514.8", "R23"),
    ("Vibration (transport)", "road transport in its case (no level set yet)",
     "-2-64 Random vibration", "514.8", "new"),
    ("Shock (landing, handling)", "3 m/s landing on two legs; drops in its "
     "case (no level set yet)", "-2-27 Shock, -2-31 Rough handling", "516.8",
     "R41"),
    ("Temperature change", "car boot at 60 C to a 25 C field (ASSUMED)",
     "-2-14 Change of temperature", "503.7", "new"),
    ("Solar radiation", "pod in sun before flight", "IEC 60068-2-5 Simulated "
     "solar radiation", "505.7", "R225"),
    ("EMC", "own motors, radios and 4G; compass interference",
     "(IEC 61000-4 series)", "(MIL-STD-461)", "R107"),
]

GEVS = [(20, 0.026), (50, 0.16), (800, 0.16), (2000, 0.026)]   # g^2/Hz, log-log


def psd_area(points):
    """Exact area under a PSD made of straight lines on log-log axes."""
    area = 0.0
    for (f1, p1), (f2, p2) in zip(points, points[1:]):
        b = math.log(p2 / p1) / math.log(f2 / f1)          # slope, power law
        if abs(b + 1) < 1e-9:
            area += p1 * f1 * math.log(f2 / f1)
        else:
            area += p1 * f1 / (b + 1) * ((f2 / f1) ** (b + 1) - 1)
    return area


def db_per_octave(points):
    out = []
    for (f1, p1), (f2, p2) in zip(points, points[1:]):
        out.append(round(10 * math.log10(p2 / p1) / math.log2(f2 / f1), 2))
    return out


def psd_at(points, f):
    for (f1, p1), (f2, p2) in zip(points, points[1:]):
        if f1 <= f <= f2:
            b = math.log(p2 / p1) / math.log(f2 / f1)
            return p1 * (f / f1) ** b
    raise ValueError(f)


def miles(fn, q, psd):
    """Response Grms of a single-degree-of-freedom part (Miles' equation)."""
    return math.sqrt(math.pi / 2 * fn * q * psd)


def scaled(points, k):
    return [(f, p * k) for f, p in points]


def arrhenius(t_use_c, t_test_c, ea_ev=0.7):
    k = 8.617333e-5                                       # eV/K
    return math.exp(ea_ev / k * (1 / (t_use_c + 273.15) - 1 / (t_test_c + 273.15)))


def coffin_manson(dt_test, dt_use, n=2.5):
    return (dt_test / dt_use) ** n


def demo_hours(mtbf, conf=0.90, r=0):
    """Total test hours to show MTBF >= mtbf at conf, with r failures allowed."""
    return mtbf * chi2.ppf(conf, 2 * r + 2) / 2


def p_pass(test_h, true_mtbf, r=0):
    """Chance of seeing r or fewer failures (Poisson) in test_h hours."""
    lam = test_h / true_mtbf
    return sum(math.exp(-lam) * lam ** k / math.factorial(k) for k in range(r + 1))


def success_run(rel, conf=0.90):
    """Flights in a row with no failure to show P(success) >= rel at conf."""
    return math.ceil(math.log(1 - conf) / math.log(rel))


def weibayes_hours(b10, n, beta, conf=0.90):
    """Hours each of n units must run, all without failure, to show B10 >= b10."""
    eta = b10 / (-math.log(0.9)) ** (1 / beta)
    return eta * (-math.log(1 - conf) / n) ** (1 / beta), eta


def main():
    out = dict(plan=PLAN)
    a = psd_area(GEVS)
    out["gevs"] = dict(points=GEVS, slopes_db_oct=db_per_octave(GEVS),
                       grms=round(math.sqrt(a), 2), published=14.1)
    # acceptance level: -3 dB on qualification (half the PSD), GEVS practice
    out["gevs_accept_grms"] = round(math.sqrt(psd_area(scaled(GEVS, 0.5))), 2)
    fc = dict(fn=30.0, zeta=0.10)
    fc["q"] = 1 / (2 * fc["zeta"])
    fc["psd"] = psd_at(GEVS, fc["fn"])
    fc["grms"] = miles(fc["fn"], fc["q"], fc["psd"])
    arm = dict(fn=168.0, zeta=0.025)
    arm["q"] = 1 / (2 * arm["zeta"])
    arm["psd"] = psd_at(GEVS, arm["fn"])
    arm["grms"] = miles(arm["fn"], arm["q"], arm["psd"])
    out["miles"] = dict(fc={k: round(v, 4) for k, v in fc.items()},
                        arm={k: round(v, 4) for k, v in arm.items()})
    out["arrhenius_40_85"] = round(arrhenius(40, 85), 2)
    out["arrhenius_40_70"] = round(arrhenius(40, 70), 2)
    out["soak_1000h_equiv"] = round(1000 * arrhenius(40, 85))
    out["coffin_manson"] = round(coffin_manson(100, 25), 1)
    mtbf = 400.0                       # Chapter 41's point estimate, hours
    out["demo"] = {r: round(demo_hours(mtbf, 0.90, r)) for r in range(4)}
    out["demo_80"] = {r: round(demo_hours(mtbf, 0.80, r)) for r in range(3)}
    t0 = demo_hours(mtbf, 0.90, 0)
    out["oc"] = {k: round(p_pass(t0, k * mtbf), 3) for k in (1, 2, 5, 10, 22)}
    out["true_mtbf_for_90pc_pass"] = round(t0 / -math.log(0.90))
    t1 = demo_hours(mtbf, 0.90, 1)
    out["oc_r1"] = {k: round(p_pass(t1, k * mtbf, 1), 3) for k in (1, 2, 5, 10)}
    fleet, h_day = 4, 3.0
    out["calendar_days"] = {r: math.ceil(h / (fleet * h_day))
                            for r, h in out["demo"].items()}
    out["success_run"] = {str(r): success_run(r) for r in (0.95, 0.99, 0.999)}
    out["success_run_95"] = {str(r): success_run(r, 0.95) for r in (0.99,)}
    wb = {}
    for n in (1, 3, 6, 12):
        t, eta = weibayes_hours(409.0, n, 3.76)
        wb[n] = round(t, 1)
    out["weibayes"] = dict(b10=409.0, beta=3.76, eta_c=round(eta, 1), hours=wb)
    # a curve for the figure: test hours vs confidence, r = 0, 1, 2
    confs = np.linspace(0.5, 0.99, 50)
    out["curve"] = dict(conf=[round(c, 3) for c in confs],
                        **{f"r{r}": [round(demo_hours(mtbf, c, r), 1)
                                     for c in confs] for r in range(3)})
    RES.mkdir(exist_ok=True)
    (RES / "envtest.json").write_text(json.dumps(out, indent=1))
    print(f"GEVS: {out['gevs']['grms']} Grms (published 14.1), slopes "
          f"{out['gevs']['slopes_db_oct']} dB/oct; acceptance "
          f"{out['gevs_accept_grms']} Grms")
    print("Miles:", out["miles"])
    print("Arrhenius 40->85 C:", out["arrhenius_40_85"], "| 40->70:",
          out["arrhenius_40_70"], "| Coffin-Manson 100/25 K:",
          out["coffin_manson"])
    print("demo hours (90 %):", out["demo"], "| 80 %:", out["demo_80"])
    print("P(pass) zero-failure test vs true MTBF multiple:", out["oc"],
          "| need", out["true_mtbf_for_90pc_pass"], "h for 90 %")
    print("P(pass) r=1:", out["oc_r1"])
    print("calendar days, 4 drones x 3 h:", out["calendar_days"])
    print("success run:", out["success_run"], out["success_run_95"])
    print("Weibayes:", out["weibayes"])


if __name__ == "__main__":
    main()

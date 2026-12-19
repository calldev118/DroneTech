"""Lab 43.6: quality in production and after the sale.

Part 1, the gauge. Before a measurement can control a process it must be good
enough: ten drones measured three times each on the end-of-line hover test split
the spread into the gauge's repeatability and the real differences between drones
(a simple gauge R&R). The PM02 (calibrated within 2 %, R75) is compared with a
shunt in the test jig. Measurement errors are ASSUMED.

Part 2, statistical process control (SPC). The hover current of 400 RD-2P drones in
the tethered test (T5 of Lab 43.5), in subgroups of five. An X-bar and R chart
with limits from the first 20 subgroups; Western Electric rules find the day a new
propeller lot (ASSUMED 1.2 A more drag) arrives. Process capability Cp and Cpk,
defects per million (DPMO) and the sigma level, before and after. Data simulated.

Part 3, traceability. Every drone's serial number, firmware hash and the lots of
its parts in a database (SQLite). A supplier warns that one ESC lot has bad
capacitors: which drones, which customers, and which have flown past 50 hours?

Part 4, after-sales. Warranty claims from Chapter 41's bearing Weibull, and the
spare parts a service centre must hold for a fleet (Poisson demand over the lead
time, 95 % chance of no stock-out). Rates ASSUMED.

    tools/venv/bin/python labs/ch43/quality.py

Writes results/quality.json.
"""
import json
import math
import sqlite3
from pathlib import Path

import numpy as np
from scipy.stats import norm, poisson

HERE = Path(__file__).resolve().parent
RES = HERE / "results"
SEED = 43

LSL, USL, TARGET = 23.0, 29.0, 26.0     # A, hover current spec (ASSUMED)
SIGMA_P = 0.65                          # A, real drone-to-drone spread
GAUGES = dict(PM02=0.26, shunt=0.05)    # A, repeatability (1 sigma)
A2, D3, D4, D2 = 0.577, 0.0, 2.114, 2.326   # constants for subgroups of 5


def grr(sigma_m, n_parts=10, n_rep=3, seed=SEED):
    rng = np.random.default_rng(seed)
    true = TARGET + SIGMA_P * rng.standard_normal(n_parts)
    y = true[:, None] + sigma_m * rng.standard_normal((n_parts, n_rep))
    s_rep = math.sqrt(np.mean(np.var(y, axis=1, ddof=1)))
    s_parts = math.sqrt(max(np.var(y.mean(axis=1), ddof=1) - s_rep ** 2 / n_rep,
                            0))
    s_tot = math.sqrt(s_rep ** 2 + s_parts ** 2)
    return dict(sigma_m=sigma_m, est_repeat=round(s_rep, 3),
                est_parts=round(s_parts, 3),
                grr_pct=round(100 * s_rep / s_tot, 1),
                p_t_pct=round(100 * 6 * s_rep / (USL - LSL), 1),
                ndc=int(1.41 * s_parts / s_rep))


def production(n=400, shift_at=250, shift=1.2, sigma_m=GAUGES["shunt"],
               seed=SEED):
    rng = np.random.default_rng(seed)
    mu = np.full(n, TARGET)
    mu[shift_at:] += shift
    return mu + math.hypot(SIGMA_P, sigma_m) * rng.standard_normal(n)


def xbar_r(x, n=5, base=20):
    g = x[: len(x) // n * n].reshape(-1, n)
    xb, r = g.mean(axis=1), np.ptp(g, axis=1)
    xbb, rb = xb[:base].mean(), r[:base].mean()
    lim = dict(center=xbb, ucl=xbb + A2 * rb, lcl=xbb - A2 * rb,
               r_center=rb, r_ucl=D4 * rb, r_lcl=D3 * rb, sigma=rb / D2)
    return xb, r, lim


def western_electric(xb, lim):
    """First subgroup breaking each rule (1-based), or None."""
    c, s = lim["center"], (lim["ucl"] - lim["center"]) / 3
    z = (xb - c) / s
    first = {}
    for i in range(len(z)):
        if abs(z[i]) > 3 and "1 beyond 3 sigma" not in first:
            first["1 beyond 3 sigma"] = i + 1
        w = z[max(0, i - 2): i + 1]
        if len(w) == 3 and "2 of 3 beyond 2 sigma" not in first:
            if (w > 2).sum() >= 2 or (w < -2).sum() >= 2:
                first["2 of 3 beyond 2 sigma"] = i + 1
        w = z[max(0, i - 4): i + 1]
        if len(w) == 5 and "4 of 5 beyond 1 sigma" not in first:
            if (w > 1).sum() >= 4 or (w < -1).sum() >= 4:
                first["4 of 5 beyond 1 sigma"] = i + 1
        w = z[max(0, i - 7): i + 1]
        if len(w) == 8 and "8 on one side" not in first:
            if (w > 0).all() or (w < 0).all():
                first["8 on one side"] = i + 1
    return first


def capability(mu, sigma):
    cp = (USL - LSL) / (6 * sigma)
    cpk = min(USL - mu, mu - LSL) / (3 * sigma)
    p = norm.sf((USL - mu) / sigma) + norm.cdf((LSL - mu) / sigma)
    dpmo = p * 1e6
    level = norm.isf(p) + 1.5 if p > 0 else float("inf")   # with 1.5 shift
    return dict(cp=round(cp, 3), cpk=round(cpk, 3), dpmo=round(dpmo, 1),
                sigma_level=round(level, 2))


# ---- Part 3: traceability ---------------------------------------------------------
def trace_db(n=400, seed=SEED):
    rng = np.random.default_rng(seed)
    db = sqlite3.connect(":memory:")
    db.executescript("""
        create table unit(serial text primary key, built int, fw text,
                          customer text, hours real);
        create table part(serial text, pn text, lot text);""")
    for k in range(n):
        sn = f"RD2P-{2701 + k:05d}"
        built = k // 20 + 1                                   # day built
        in_service = 60 - built                               # days, ASSUMED
        hours = float(rng.gamma(2.0, 0.6 * in_service / 2))   # 0.6 h a day
        cust = f"C{rng.integers(1, 61):03d}"
        db.execute("insert into unit values (?,?,?,?,?)",
                   (sn, built, "4.7.3-rd2p-a1f3", cust, round(hours, 1)))
        for j in range(4):                                    # 4 ESCs, 4 motors
            esc_no = 4 * k + j
            db.execute("insert into part values (?,?,?)",
                       (sn, "RD2-202", f"E-{2601 + esc_no // 100}"))
            db.execute("insert into part values (?,?,?)",
                       (sn, "RD2-201", f"M-{3101 + (4 * k + j) // 200}"))
        db.execute("insert into part values (?,?,?)",
                   (sn, "RD2-301", f"C-{5501 + (8 * k) // 400}"))
        db.execute("insert into part values (?,?,?)",
                   (sn, "RD2-401", f"FC-{880000 + k}"))
    return db


def recall(db, lot="E-2611"):
    q = """select u.serial, u.customer, u.hours, count(*) from unit u
           join part p on p.serial = u.serial
           where p.pn = 'RD2-202' and p.lot = ? group by u.serial"""
    rows = db.execute(q, (lot,)).fetchall()
    return dict(lot=lot, drones=len(rows),
                escs=sum(r[3] for r in rows),
                customers=len({r[1] for r in rows}),
                over_50h=sum(1 for r in rows if r[2] > 50),
                serials=[rows[0][0], rows[-1][0]] if rows else [])


# ---- Part 4: after-sales ------------------------------------------------------------
BETA, ETA = 3.76, 744.0          # Chapter 41: motor bearings, hours
HOURS_YEAR = 150.0               # flight hours a year per drone (ASSUMED)
FLEET = 200                      # drones in service
LEAD_WEEKS = 6                   # resupply lead time (ASSUMED, imports)
# part: (failures or damage per flight hour per drone, all ASSUMED)
DEMAND = dict(propeller_pair=1 / 40, arm_assembly=1 / 400, esc=4 * 3e-5 * 10,
              gnss=1 / 5000, landing_leg=1 / 600, motor=None)


def weibull_f(t, beta=BETA, eta=ETA):
    return 1 - math.exp(-(t / eta) ** beta)


def warranty():
    out = {}
    for years in (1, 2):
        f = weibull_f(HOURS_YEAR * years)
        per_drone = 1 - (1 - f) ** 4
        out[years] = dict(f_motor=round(f, 5), p_drone=round(per_drone, 4),
                          cost_per_drone=round(per_drone * (5000 + 1000 + 500)))
    return out


def motor_rate(t0, dt=LEAD_WEEKS / 52 * HOURS_YEAR):
    """Weibull failures per hour for motors aged t0 hours (4 per drone)."""
    return 4 * (weibull_f(t0 + dt) - weibull_f(t0)) / ((1 - weibull_f(t0)) * dt)


def spares(fleet_age_h=300.0, fill=0.95):
    hours = FLEET * HOURS_YEAR * LEAD_WEEKS / 52       # fleet hours in a lead time
    out = {}
    for part, rate in DEMAND.items():
        r = motor_rate(fleet_age_h) if part == "motor" else rate
        mean = r * hours
        out[part] = dict(mean=round(mean, 2), stock=int(poisson.ppf(fill, mean)))
    return out


def main():
    out = dict(spec=dict(lsl=LSL, usl=USL, target=TARGET, sigma_p=SIGMA_P))
    out["grr"] = {k: grr(v) for k, v in GAUGES.items()}
    x = production()
    xb, r, lim = xbar_r(x)
    out["limits"] = {k: round(v, 3) for k, v in lim.items()}
    out["rules"] = western_electric(xb, lim)
    out["shift_subgroup"] = 250 // 5 + 1
    out["xbar"] = [round(v, 3) for v in xb]
    out["r"] = [round(v, 3) for v in r]
    out["before"] = capability(x[:250].mean(), x[:250].std(ddof=1))
    out["after"] = capability(x[250:].mean(), x[250:].std(ddof=1))
    out["model_before"] = capability(TARGET, math.hypot(SIGMA_P, 0.05))
    out["model_after"] = capability(TARGET + 1.2, math.hypot(SIGMA_P, 0.05))
    out["pm02_line"] = capability(TARGET, math.hypot(SIGMA_P, GAUGES["PM02"]))
    db = trace_db()
    out["recall"] = recall(db)
    out["recall_motor"] = recall_motor = db.execute(
        "select count(distinct serial) from part where lot = 'M-3104'"
    ).fetchone()[0]
    out["warranty"] = warranty()
    out["spares_young"] = spares(150.0)
    out["spares_old"] = spares(600.0)
    RES.mkdir(exist_ok=True)
    (RES / "quality.json").write_text(json.dumps(out, indent=1))
    print("gauge R&R:", out["grr"])
    print("limits:", out["limits"])
    print("rules first broken (subgroup):", out["rules"], "| shift at",
          out["shift_subgroup"])
    print("before:", out["before"], "| after:", out["after"])
    print("model before/after:", out["model_before"], out["model_after"],
          "| PM02 as gauge:", out["pm02_line"])
    print("recall:", out["recall"], "| motor lot M-3104 in", recall_motor)
    print("warranty:", out["warranty"])
    print("spares at 150 h:", out["spares_young"])
    print("spares at 600 h:", out["spares_old"])


if __name__ == "__main__":
    main()

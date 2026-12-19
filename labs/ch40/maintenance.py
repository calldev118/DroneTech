"""Lab 40.5: maintenance from the logs: pack health, trend watching and the service plan.

1  Pack health. Lab 40.3 measured the pack's resistance from each log (fit V = E - R I - k t
   to every armed sample). R64 retires a pack at 1.5 times its resistance when new.
2  Trends. A drone is serviced like a car (by hours and cycles) AND watched like a patient
   (by trends). 150 flights of one RD-2 are made up here (ASSUMED numbers, labelled so):
   each flight's hover power, vibration, motor spread and pack resistance, with normal
   scatter, a motor bearing that starts to wear at flight 60 (vibration creeps up
   0.06 m/s/s per flight), a nicked prop at flight 110 (a step), and a pack that ages
   0.12 mOhm per cycle. Two detectors watch each number: Shewhart's 3-sigma limits (an
   alarm when one flight is far out) and a CUSUM (an alarm when small shifts keep adding
   up). Which finds the bearing first?
3  The plan. RD-2's service items by flights, hours, cycles or calendar (intervals ASSUMED
   from common practice; the manufacturer's numbers win when there are any), and what a
   year of a 4-flights-a-day survey job asks for.

    tools/venv/bin/python labs/ch40/maintenance.py

Writes results/maintenance.json and results/maintenance_series.npz.
"""
import json
from pathlib import Path

import numpy as np

HERE = Path(__file__).resolve().parent
RES = HERE / "results"
R_NEW = 28.1                     # mOhm, RD-2's supply (Chapter 20)
N = 150
BASE = dict(power=218.0, vibe=4.0, spread=1.5, pack_r=R_NEW)
SIGMA = dict(power=4.0, vibe=0.6, spread=0.5, pack_r=0.8)      # flight-to-flight scatter


def pack_health():
    d = json.loads((RES / "doctor.json").read_text())
    out = {}
    for x in d["exams"]:
        if x["truth"] in ("healthy", "worn pack"):
            r = x["measured"]["pack_r_mohm"]
            out[x["truth"]] = dict(r_mohm=r, ratio=round(r / R_NEW, 2),
                                   retire=bool(r > 1.5 * R_NEW),
                                   ardupilot_estimate=x["measured"]["pack_r_ap_mohm"])
    out["limit_mohm"] = round(1.5 * R_NEW, 1)
    return out


def fleet(seed=40):
    rng = np.random.default_rng(seed)
    k = np.arange(1, N + 1)
    x = {m: BASE[m] + SIGMA[m] * rng.standard_normal(N) for m in BASE}
    wear = np.clip(k - 60, 0, None) * 0.06                  # bearing: from flight 60
    x["vibe"] += wear
    x["power"] += np.clip(k - 60, 0, None) * 0.05          # a worn bearing costs a little power
    nick = k >= 110
    x["vibe"] += 5.0 * nick                                 # a nicked prop: a step
    x["spread"] += 3.0 * nick
    x["pack_r"] += 0.12 * (k - 1)                           # ageing pack, 1 cycle per flight
    return k, x


def shewhart(y, n0=30):
    """Upper 3-sigma limit from the first n0 flights; the first flight above it."""
    mu, sd = np.mean(y[:n0]), np.std(y[:n0], ddof=1)
    hit = np.nonzero(y - mu > 3 * sd)[0]
    hit = hit[hit >= n0]
    return (int(hit[0]) + 1 if len(hit) else None), mu, sd


def cusum(y, n0=30, k=0.5, h=5.0):
    """Upper CUSUM in units of the baseline sigma: S = max(0, S + z - k); alarm at S > h."""
    mu, sd = np.mean(y[:n0]), np.std(y[:n0], ddof=1)
    s, out, first = 0.0, [], None
    for i, v in enumerate(y):
        s = max(0.0, s + (v - mu) / sd - k) if i >= n0 else 0.0
        out.append(s)
        if first is None and s > h:
            first = i + 1
    return first, np.array(out)


def monte_carlo(runs=500):
    """The same fleet with 500 different random scatters: how early does each detector find
    the bearing (wear starts at flight 60), and how often does it cry wolf before that?"""
    res = {}
    for name, fn in (("shewhart", lambda y: shewhart(y)[0]), ("cusum", lambda y: cusum(y)[0])):
        first = np.array([fn(fleet(seed)[1]["vibe"]) or N + 1 for seed in range(runs)])
        ok = first >= 60
        res[name] = dict(false_alarm=round(float(np.mean(~ok)), 3),
                         median_flight=float(np.median(first[ok])),
                         p90_flight=float(np.percentile(first[ok], 90)))
    return res


PLAN = [  # item, interval, what is done (intervals ASSUMED unless a design-log row is given)
    ("Pre- and post-flight checks", "every flight", "props, arms, connectors (R60), "
     "pack voltage and temperature, motor bells by hand (R69)"),
    ("Log review", "every flight", "VIBE, motor outputs, ERR, pack resistance (R147)"),
    ("Propellers", "every flight; replace at 50 h", "nicks, cracks, balance; any damage: "
     "replace in pairs"),
    ("Pack capacity test", "every 50 cycles (R64)", "full discharge at 1C on the bench; "
     "retire under 80 % or over 1.5 x new resistance"),
    ("Motors", "every 25 h", "bearing feel and noise, play, phase resistance within 5 % "
     "(R70), magnet check"),
    ("Frame and fasteners", "every 25 h", "arm cracks, thread-locker, landing gear, "
     "vibration mounts"),
    ("Compass, accelerometer", "every 50 h, after a crash or a big hardware change",
     "calibrations, compass-motor check"),
    ("Firmware and parameters", "every release, read the notes first", "update on the "
     "bench, read back all parameters (Ch 39), re-fly T1 and T2"),
    ("Annual overhaul", "every 12 months or 300 h", "all of the above, plus new motor "
     "bearings, connectors and wiring inspection"),
]


def year_plan(flights_per_day=4, minutes=25, days=250, packs=3):
    hours = flights_per_day * minutes / 60 * days
    cycles_per_pack = flights_per_day * days / packs
    return dict(flights=flights_per_day * days, hours=round(hours, 1),
                prop_sets=int(np.ceil(hours / 50)), motor_checks=int(hours // 25),
                capacity_tests_per_pack=int(cycles_per_pack // 50),
                cycles_per_pack=round(cycles_per_pack, 0),
                compass_checks=int(hours // 50))


def main():
    RES.mkdir(exist_ok=True)
    out = {}
    if (RES / "doctor.json").exists():
        out["pack"] = pack_health()
    k, x = fleet()
    det = {}
    for m in ("vibe", "spread", "power"):
        sh, mu, sd = shewhart(x[m])
        cu, s = cusum(x[m])
        det[m] = dict(shewhart=sh, cusum=cu, mean=round(float(mu), 2), sigma=round(float(sd), 3))
        x[f"{m}_cusum"] = s
    out["monte_carlo"] = monte_carlo()
    i = int(np.nonzero(x["pack_r"] > 1.5 * R_NEW)[0][0]) + 1
    out.update(detect=det, pack_retire_flight=i, plan=PLAN, year=year_plan(),
               assumed="fleet numbers and intervals are illustrative, not measured")
    (RES / "maintenance.json").write_text(json.dumps(out, indent=1))
    np.savez_compressed(RES / "maintenance_series.npz", k=k, **x)
    print(json.dumps({k: v for k, v in out.items() if k != "plan"}, indent=1))


if __name__ == "__main__":
    main()

"""Lab 41.5: reliability numbers from fleet records, and a software-assurance test.

Part 1 (reliability). The records here are SIMULATED (seeded), standing in for RD-2's
FRACAS log until it has real ones; the methods are the point.
    1  MTBF from fleet hours and failures, with its 90 % one-sided lower bound (chi-square);
    2  the zero-failure demonstration: failure-free hours needed to show an MTBF at a
       confidence C: T = MTBF x ln(1 / (1 - C));
    3  Weibull life of a motor's bearings fitted by maximum likelihood to 20 motors,
       some still running (right-censored); B10 life and a replacement interval;
    4  reliability growth (Crow-AMSAA): failures logged during development, fitted to
       N(t) = lambda t^beta; the instantaneous MTBF at the end.

Part 2 (software assurance). The decisions of Copter::parachute_check() as plain C
(mcdc/chute_rule.c), compiled with GCC's MC/DC instrumentation (-fcondition-coverage,
GCC 14) and run with two test sets: five tests written from the documented behaviour,
and those plus the tests that make each condition independently change its decision.
gcov --conditions counts the condition outcomes covered. cppcheck looks at the same file
and at ArduPilot's crash_check.cpp.

    tools/venv/bin/python labs/ch41/reliability.py

Writes results/reliability.json.
"""
import json
import math
import re
import shutil
import subprocess
from pathlib import Path

import numpy as np
from scipy import optimize, stats

HERE = Path(__file__).resolve().parent
ROOT = HERE.parents[1]
RES = HERE / "results"
BUILD = ROOT / "tools" / "sitl" / "run-ch41" / "mcdc"
CPPCHECK = ROOT / "tools" / "cppcheck" / "run.sh"


# ------------------------------------------------------------------ 1 MTBF
def mtbf(hours, failures, conf=0.90):
    point = hours / failures if failures else math.inf
    lower = 2 * hours / stats.chi2.ppf(conf, 2 * failures + 2)
    return dict(hours=hours, failures=failures, point=point, lower=lower)


def demo_hours(target_mtbf, conf):
    return target_mtbf * math.log(1 / (1 - conf))


# ------------------------------------------------------------------ 3 Weibull
def weibull_data(n=20, beta=2.5, eta=900.0, stop=700.0, seed=41):
    """n motors, true life Weibull(beta, eta); the record ends at `stop` hours, so
    motors still turning then are censored. Each motor entered service at a different
    time, so its observation window is stop minus its start."""
    rng = np.random.default_rng(seed)
    life = eta * rng.weibull(beta, n)
    window = stop - rng.uniform(0, 400, n)
    t = np.minimum(life, window)
    failed = life <= window
    return np.round(t, 1), failed


def weibull_mle(t, failed):
    """Maximum likelihood with right-censoring. For a given beta, eta has a closed form;
    beta solves the profile equation."""
    r = failed.sum()
    lnt = np.log(t)

    def g(b):
        tb = t ** b
        return (np.sum(tb * lnt) / np.sum(tb) - 1 / b - lnt[failed].mean())
    beta = optimize.brentq(g, 0.1, 20)
    eta = (np.sum(t ** beta) / r) ** (1 / beta)
    return float(beta), float(eta)


def b_life(beta, eta, p):
    return eta * (-math.log(1 - p)) ** (1 / beta)


# ------------------------------------------------------------------ 4 Crow-AMSAA
def growth_data(beta=0.6, lam=0.35, T=600.0, seed=7):
    """Failure times of a power-law process N(t) = lam t^beta up to T hours."""
    rng = np.random.default_rng(seed)
    n = rng.poisson(lam * T ** beta)
    u = np.sort(rng.uniform(0, 1, n))
    return np.round(T * u ** (1 / beta), 1), T


def crow_amsaa(times, T):
    n = len(times)
    beta = n / np.sum(np.log(T / times))
    lam = n / T ** beta
    inst = 1 / (lam * beta * T ** (beta - 1))
    return dict(n=n, beta=float(beta), lam=float(lam), mtbf_cum=float(T / n),
                mtbf_inst=float(inst))


# ------------------------------------------------------------------ part 2: MC/DC
# enabled armed released mode_ok landed count alt_cm alt_min_m angle baro baro0 limit
REQ = ["1 1 0 1 0 0 2000 10 5 20 20 400",          # flying normally: nothing
       "1 1 0 1 0 399 2000 10 45 18 20 400",       # 1 s out of control, falling: release
       "1 1 0 1 1 0 2000 10 45 20 20 400",         # landed: reset
       "1 1 0 1 0 0 500 10 45 20 20 400",          # first loss below 10 m: nothing
       "1 1 0 1 0 5 2000 10 45 20 20 400"]         # out of control but not falling: reset
MCDC_EXTRA = ["0 1 0 1 0 0 2000 10 45 18 20 400",  # chute disabled
              "1 0 0 1 0 0 2000 10 45 18 20 400",  # disarmed
              "1 1 1 1 0 0 2000 10 45 18 20 400",  # already released
              "1 1 0 0 0 0 2000 10 45 18 20 400",  # mode without crash check (Acro)
              "1 1 0 1 0 5 500 10 45 18 20 400",   # low, but not the first loss: go on
              "1 1 0 1 0 0 500 0 45 18 20 400",    # low, CHUTE_ALT_MIN 0 (no check)
              "1 1 0 1 0 7 2000 10 5 20 20 400",   # back in control: count down
              "1 1 0 1 0 400 2000 10 45 18 20 400",  # count already at the limit
              "1 1 0 1 0 0 2000 10 45 20 0 400",   # first pass out of control: record
              "1 1 0 1 0 5 2000 10 45 18 20 400"]  # falling, 6 of 400: count up


def gcc14():
    """GCC 14 or later and its gcov: -fcondition-coverage (MC/DC) is new in GCC 14.
    Ubuntu 24.04's own gcc is 13, so there: sudo apt install gcc-14"""
    for cc, cov in (("gcc-15", "gcov-15"), ("gcc-14", "gcov-14"), ("gcc", "gcov")):
        if shutil.which(cc) and shutil.which(cov):
            v = subprocess.run([cc, "-dumpversion"], capture_output=True, text=True).stdout
            if int(v.split(".")[0]) >= 14:
                return cc, cov
    raise SystemExit("Lab 41.5's MC/DC needs GCC 14 or later "
                     "(Ubuntu 24.04: sudo apt install gcc-14)")


def run_set(name, tests):
    cc, cov = gcc14()
    d = BUILD / name
    shutil.rmtree(d, ignore_errors=True)
    d.mkdir(parents=True)
    src = d / "chute_rule.c"
    shutil.copyfile(HERE / "mcdc" / "chute_rule.c", src)
    subprocess.run([cc, "-O0", "-fcondition-coverage", "-fprofile-arcs",
                    "-ftest-coverage", "chute_rule.c", "-o", "rule"], cwd=d, check=True)
    r = subprocess.run(["./rule"], cwd=d, input="\n".join(tests) + "\n",
                       capture_output=True, text=True, check=True)
    subprocess.run([cov, "--conditions", "rule-chute_rule.gcda"], cwd=d, check=True,
                   capture_output=True)
    gcov = (d / "chute_rule.c.gcov").read_text()
    cov = [tuple(map(int, m)) for m in re.findall(r"condition outcomes covered (\d+)/(\d+)",
                                                  gcov)]
    missing = re.findall(r"condition +(\d+) not covered \((\w+)\)", gcov)
    return dict(tests=len(tests), outputs=r.stdout.split("\n")[:-1],
                covered=sum(a for a, _ in cov), outcomes=sum(b for _, b in cov),
                decisions=len(cov), missing=len(missing))


def cppcheck(path):
    if CPPCHECK.exists():                 # the copy unpacked into tools/ (Appendix I)
        cmd = ["sh", str(CPPCHECK)]
    elif shutil.which("cppcheck"):        # or sudo apt install cppcheck
        cmd = ["cppcheck"]
    else:
        return None
    r = subprocess.run(cmd + ["--enable=warning,style,performance,"
                        "portability", "--quiet", "--template={file}:{line}:{id}",
                        str(path)], capture_output=True, text=True, timeout=300)
    lines = [x for x in r.stderr.splitlines() if re.match(r".+:\d+:", x)]
    own = [x for x in lines if x.startswith(str(path)) and not x.split(":")[1] == "0"]
    return dict(findings_in_file=len(own), findings_in_headers=len(lines) - len(own),
                ids=sorted({x.split(":")[-1] for x in lines}))


def main():
    out = {}
    out["mtbf"] = mtbf(1200.0, 3)
    out["demo"] = {f"MTBF {m:,} h at {c:.0%}": round(demo_hours(m, c))
                   for m in (1_000, 10_000) for c in (0.6, 0.9)}
    t, f = weibull_data()
    beta, eta = weibull_mle(t, f)
    out["weibull"] = dict(n=int(len(t)), failed=int(f.sum()), beta=beta, eta=eta,
                          b10=b_life(beta, eta, 0.10), b1=b_life(beta, eta, 0.01),
                          true=dict(beta=2.5, eta=900.0, b10=b_life(2.5, 900, 0.1)),
                          data=[[float(a), bool(b)] for a, b in zip(t, f)])
    times, T = growth_data()
    out["growth"] = dict(crow_amsaa(times, T), T=T, times=times.tolist(),
                         true=dict(beta=0.6, lam=0.35))
    out["mcdc"] = dict(requirements=run_set("req", REQ),
                       mcdc=run_set("mcdc", REQ + MCDC_EXTRA))
    out["cppcheck"] = dict(rule=cppcheck(HERE / "mcdc" / "chute_rule.c"),
                           crash_check=cppcheck(ROOT / "tools/sitl/ardupilot/ArduCopter/"
                                                "crash_check.cpp"))
    RES.mkdir(exist_ok=True)
    (RES / "reliability.json").write_text(json.dumps(out, indent=1, default=float))
    print({k: (round(v, 1) if isinstance(v, float) else v) for k, v in out["mtbf"].items()})
    print(out["demo"])
    w = out["weibull"]
    print("weibull", w["n"], w["failed"], round(w["beta"], 2), round(w["eta"], 0),
          round(w["b10"], 0), round(w["b1"], 0), w["true"])
    g = out["growth"]
    print("growth", g["n"], round(g["beta"], 3), round(g["lam"], 3), round(g["mtbf_cum"], 1),
          round(g["mtbf_inst"], 1))
    for k, v in out["mcdc"].items():
        print(k, v["tests"], f"{v['covered']}/{v['outcomes']}", v["decisions"], v["missing"])
    print(out["cppcheck"])


if __name__ == "__main__":
    main()

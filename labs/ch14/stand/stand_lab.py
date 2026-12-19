"""Lab 14.1: test RD-2's motor and propeller on a thrust stand, and feed the results back.

Two files from the stand (format in labs/ch14/README.md):
  sweep.csv  one row per throttle step: throttle_pct, thrust_g, torque_nmm, rpm, volts, amps
             (volts and amps at the ESC input), with the air's pressure and temperature in the
             two '#' lines at the top
  heat.csv   one row every 5 s of a heat run: t_s, amps, rpm, t_winding_c, t_air_c
The analysis:
  1. air density from pressure and temperature; thrust and power coefficients C_T, C_P at each
     step; the propeller's figure of merit; grams per watt; motor+ESC efficiency
  2. the propeller against the UIUC data of Chapter 7 (k_thrust, k_power), corrected to the
     same air, and RD-2's hover and thrust budget recomputed with the measured propeller
  3. the heat run: a first-order fit T = T_air + dT_ss (1 - exp(-t / tau)) to the winding
     temperature, and the time to 100 C at 12 and 13.5 A on a 40 C day
Without files it makes and analyses a SIMULATED example: a "true" propeller 3.5 % weaker in
thrust and 2 % hungrier in power than the UIUC data, the measured motor of Lab 13.1, a lab in
Bengaluru (920 m, 28 C), meter noise, and Chapter 13's thermal model with changed constants.

    python3 stand/stand_lab.py [sweep.csv heat.csv]
"""
import math
import sys
from pathlib import Path

import numpy as np
from scipy.optimize import curve_fit, least_squares

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
import system as S  # noqa: E402

sys.path.insert(0, str(S.LABS / "ch13" / "thermal"))
import thermal as TH  # noqa: E402  Chapter 13

D = S.rotor.RD2_D
R_AIR = 287.05
TRUE = dict(k_thrust=0.965, k_power=1.02, kv=768, rm=0.176, io=0.41, p_kpa=90.9, t_air=28.0,
            v_supply=16.0, r_supply=0.030, c_w=16.0, r_ba=1.7)


def rho_from(p_kpa, t_c):
    return p_kpa * 1000 / (R_AIR * (t_c + 273.15))


# ---- the simulated stand ------------------------------------------------------------------------
def _stand_point(mot, duty, rho, kt, kp):
    """One motor on the stand from a supply: solve rpm (bisection), as system.chain does."""
    lo, hi = 200.0, 20000.0
    for _ in range(60):
        rpm = 0.5 * (lo + hi)
        q, t = S.M.prop_torque(rpm, rho)
        q, t = q * kp, t * kt
        pt = mot.point(rpm, q)
        i = pt["i"]
        p_esc = i * i * S.M.R_ESC + S.M.P_SW_PER_A * i
        i_in = (pt["p_in"] + p_esc) / TRUE["v_supply"]
        v_in = TRUE["v_supply"] - i_in * TRUE["r_supply"]
        i_in = (pt["p_in"] + p_esc) / v_in
        if pt["v"] > duty * v_in - i * S.M.R_ESC:
            hi = rpm
        else:
            lo = rpm
    return dict(rpm=rpm, thrust=t, torque=q, v=v_in, i=i_in, i_m=i)


def make_example(sweep_path, heat_path, seed=14):
    rng = np.random.default_rng(seed)
    mot = S.M.Motor(TRUE["kv"], TRUE["rm"], TRUE["io"], l_ll=40e-6)
    rho = rho_from(TRUE["p_kpa"], TRUE["t_air"])
    with open(sweep_path, "w") as f:
        f.write(f"# pressure_kpa={TRUE['p_kpa']}\n# air_c={TRUE['t_air']}\n")
        f.write("throttle_pct,thrust_g,torque_nmm,rpm,volts,amps\n")
        for thr in range(10, 91, 10):      # 90 % at most: 100 % passes 8,000 rpm
            p = _stand_point(mot, thr / 100, rho, TRUE["k_thrust"], TRUE["k_power"])
            f.write(f"{thr},{p['thrust'] / S.G * 1000 + rng.normal(0, 2):.1f},"
                    f"{p['torque'] * 1000 + rng.normal(0, 0.4):.2f},"
                    f"{p['rpm'] + rng.normal(0, 8):.0f},{p['v'] + rng.normal(0, 0.01):.3f},"
                    f"{p['i'] + rng.normal(0, 0.03):.3f}\n")
    # heat run: 120 s at about the cap's current per motor, then 240 s at hover current
    hi = _stand_point(mot, 0.86, rho, TRUE["k_thrust"], TRUE["k_power"])
    lo = _stand_point(mot, 0.57, rho, TRUE["k_thrust"], TRUE["k_power"])
    old = (TH.C_W, TH.R_BA_5000)
    TH.C_W, TH.R_BA_5000 = TRUE["c_w"], TRUE["r_ba"]
    a = TH.simulate(mot, [(120, hi["i_m"], hi["rpm"]), (240, lo["i_m"], lo["rpm"])], dt=0.5,
                    t_air=TRUE["t_air"])
    TH.C_W, TH.R_BA_5000 = old
    with open(heat_path, "w") as f:
        f.write("t_s,amps,rpm,t_winding_c,t_air_c\n")
        f.write(f"0,0,0,{TRUE['t_air']:.2f},{TRUE['t_air']}\n")
        for row in a[9::10]:
            f.write(f"{row[0]:.0f},{row[4]:.2f},{(hi if row[0] <= 120 else lo)['rpm']:.0f},"
                    f"{row[1] + rng.normal(0, 0.3):.2f},{TRUE['t_air']}\n")


# ---- the analysis -------------------------------------------------------------------------------
def read_sweep(path):
    meta = {}
    lines = Path(path).read_text().splitlines()
    for ln in lines:
        if ln.startswith("#") and "=" in ln:
            k, v = ln[1:].strip().split("=")
            meta[k.strip()] = float(v)
    n_meta = sum(1 for ln in lines if ln.startswith("#"))
    data = np.genfromtxt(path, delimiter=",", names=True, skip_header=n_meta)
    return meta, data


def analyse_sweep(path):
    meta, d = read_sweep(path)
    rho = rho_from(meta["pressure_kpa"], meta["air_c"])
    n = d["rpm"] / 60
    thrust = d["thrust_g"] / 1000 * S.G
    torque = d["torque_nmm"] / 1000
    ct = thrust / (rho * n ** 2 * D ** 4)
    cp = 2 * math.pi * torque / (rho * n ** 2 * D ** 5)
    p_shaft = torque * d["rpm"] * S.RPM2RAD
    p_el = d["volts"] * d["amps"]
    fm = np.sqrt(2 / math.pi) * ct ** 1.5 / cp
    r_u, ct_u, cp_u = S.rotor.static(S.PROP)
    ct_ref = np.interp(d["rpm"], r_u, ct_u)
    cp_ref = np.interp(d["rpm"], r_u, cp_u)
    use = d["rpm"] > 3000
    k_t = float(np.mean(ct[use] / ct_ref[use]))
    k_p = float(np.mean(cp[use] / cp_ref[use]))
    print(f"Air: {meta['pressure_kpa']} kPa, {meta['air_c']} C -> rho {rho:.3f} kg/m^3 "
          f"({rho / S.RHO0:.1%} of sea level)")
    print(" thr   rpm  thrust_g  C_T     C_P      FM    g/W   motor+ESC")
    for k in range(len(d)):
        print(f" {d['throttle_pct'][k]:3.0f} {d['rpm'][k]:6.0f} {d['thrust_g'][k]:8.0f} "
              f"{ct[k]:.4f} {cp[k]:.5f} {fm[k]:5.3f} {d['thrust_g'][k] / p_el[k]:5.2f} "
              f"{p_shaft[k] / p_el[k]:6.1%}")
    print(f"Propeller against UIUC (rpm > 3,000): thrust x {k_t:.3f}, power x {k_p:.3f}")
    rows = [(d["throttle_pct"][k], d["rpm"][k], d["thrust_g"][k], ct[k], cp[k], fm[k],
             d["thrust_g"][k] / p_el[k], p_shaft[k] / p_el[k], ct_ref[k], cp_ref[k])
            for k in range(len(d))]
    S.write_csv("lab141_sweep.csv", ["thr", "rpm", "thrust_g", "ct", "cp", "fm", "g_per_w",
                                     "eta_me", "ct_uiuc", "cp_uiuc"], rows)
    return k_t, k_p


def first_order(t, dt_ss, tau):
    return dt_ss * (1 - np.exp(-t / tau))


def analyse_heat(path, mot):
    d = np.genfromtxt(path, delimiter=",", names=True)
    t_air = float(d["t_air_c"][0])
    hot = d["t_s"] <= 120
    (dt_ss, tau), _ = curve_fit(first_order, d["t_s"][hot], d["t_winding_c"][hot] - t_air,
                                p0=(80, 100))
    i_test = float(np.median(d["amps"][hot & (d["amps"] > 0)]))
    rpm_test = float(np.median(d["rpm"][hot & (d["rpm"] > 0)]))
    def loss(i, rpm):                       # W: copper (warm, +25 %) and no-load losses
        return i * i * mot.rm * 1.25 + mot.io * rpm / mot.kv

    print(f"Heat run at {i_test:.1f} A, {rpm_test:.0f} rpm: first-order fit dT_ss {dt_ss:.1f} K, "
          f"tau {tau:.0f} s")
    d0 = dt_ss * loss(6.7, 5150) / loss(i_test, rpm_test)      # rise in a long hover (Li-ion)
    print(f"   predicted rise in hover (6.7 A): {d0:.1f} K, so {40 + d0:.0f} C on a 40 C day")
    out = []
    for i, rpm in ((12.0, 7000), (13.5, 7300)):
        dss = dt_ss * loss(i, rpm) / loss(i_test, rpm_test)
        lim = 100.0 - 40.0
        t_lim = tau * math.log((dss - d0) / (dss - lim)) if dss > lim else float("inf")
        print(f"   {i:4.1f} A after a hover, 40 C day: steady rise {dss:5.1f} K, 100 C after "
              f"{t_lim:5.0f} s")
        out.append((i, dss, t_lim))
    # the two-node model of Chapter 13 fitted to the whole run (heat-up AND the hover after it):
    # its winding capacity and bell-to-air resistance are the unknowns, the rest as in Ch 13
    sched = [(120, i_test, rpm_test),
             (float(d["t_s"][-1]) - 120, float(np.median(d["amps"][~hot])),
              float(np.median(d["rpm"][~hot])))]

    def model(c_w, r_ba):
        old = (TH.C_W, TH.R_BA_5000)
        TH.C_W, TH.R_BA_5000 = c_w, r_ba
        a = TH.simulate(mot, sched, dt=0.5, t_air=t_air)
        TH.C_W, TH.R_BA_5000 = old
        return a

    def resid(x):
        a = model(*x)
        return np.interp(d["t_s"][1:], a[:, 0], a[:, 1]) - d["t_winding_c"][1:]

    fit = least_squares(resid, x0=(TH.C_W, TH.R_BA_5000), bounds=([3, 0.3], [60, 6]))
    c_w, r_ba = fit.x
    print(f"Two-node fit (Chapter 13's model): C_W {c_w:.1f} J/K (Ch 13 assumed {TH.C_W}), "
          f"R_BA {r_ba:.2f} K/W (assumed {TH.R_BA_5000}); rms error "
          f"{np.sqrt(np.mean(fit.fun ** 2)):.2f} K")
    old = (TH.C_W, TH.R_BA_5000)
    TH.C_W, TH.R_BA_5000 = c_w, r_ba
    hov = TH.simulate(mot, [(900, 6.7, 5150)], t_air=40.0)
    start = tuple(hov[-1, 1:4])
    print(f"   hover (6.7 A) on a 40 C day settles at {start[0]:.0f} C in the windings")
    two = []
    for i, rpm in ((12.0, 7000), (13.4, 7200)):
        t2 = TH.time_to_limit(mot, i, rpm, start)
        print(f"   {i:4.1f} A after a hover, 40 C day: 100 C after {t2:5.0f} s")
        two.append((i, t2))
    TH.C_W, TH.R_BA_5000 = old
    a = model(c_w, r_ba)
    S.write_csv("lab141_heat.csv", ["t_s", "t_winding_c", "fit1_c", "fit2_c"],
                [(t, tw, t_air + first_order(t, dt_ss, tau) if t <= 120 else float("nan"),
                  float(np.interp(t, a[:, 0], a[:, 1])))
                 for t, tw in zip(d["t_s"], d["t_winding_c"])])
    return dt_ss, tau, out, (c_w, r_ba, two)


def feed_back(k_t, k_p):
    """RD-2 with the measured propeller: hover and the thrust budget's worst corner."""
    li = S.PACKS["liion2"]
    m = S.drone_mass(li)
    res = {}
    for label, kt, kp in (("UIUC data", 1.0, 1.0), ("measured", k_t, k_p)):
        S.set_prop_scale(kt, kp)
        e = S.endurance(li, p_extra=6.0 / 0.9)
        tw = S.thrust_to_weight(li, soc=0.2, rho=S.R4_RHO, t_c=40.0)
        tw45 = S.thrust_to_weight(li, soc=0.2, rho=S.R4_RHO, t_c=40.0, i_cap=45.0)
        res[label] = (e["p"], e["t20"], tw["tw"], tw45["tw"], tw45["i_m"])
        print(f"   {label:10s}: hover {e['p']:6.1f} W, {e['t20']:5.1f} min; T/W at 20 %, R4 corner "
              f"{tw['tw']:.2f} (cap 40 A), {tw45['tw']:.2f} (cap 45 A, {tw45['i_m']:.1f} A/motor)")
    S.set_prop_scale(1.0, 1.0)
    return res


def main():
    here = S.RESULTS
    if len(sys.argv) >= 3:
        sweep, heat = sys.argv[1], sys.argv[2]
    else:
        sweep, heat = here / "example_sweep.csv", here / "example_heat.csv"
        here.mkdir(exist_ok=True)
        make_example(sweep, heat)
        print("SIMULATED example (no files given): see the docstring for its 'true' values.\n")
    k_t, k_p = analyse_sweep(sweep)
    print()
    mot = S.M.Motor(TRUE["kv"], TRUE["rm"], TRUE["io"], l_ll=40e-6)
    analyse_heat(heat, mot)
    print("\nRD-2 (two 4S1P P45B packs) with this propeller:")
    feed_back(k_t, k_p)


if __name__ == "__main__":
    main()

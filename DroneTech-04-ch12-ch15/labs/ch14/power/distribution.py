"""Power distribution and sensing for RD-2 on two Li-ion packs (Section 14.7).

1. The power module: Holybro PM02 V3 (datasheet: 2S-12S; PCB 60 A continuous, 100 A for
   < 60 s; sensing to 120 A; 5.2 V 3 A; BATT_VOLT_MULT 18.182, BATT_AMP_PERVLT 36.364; its own
   XT60 and 12 AWG leads rated 30 A continuous, 60 A burst). Currents, resolution, mAh error.
2. Failsafe settings for the Li-ion pair, from the cell model's resting-voltage curve.
3. Two packs in parallel: two equivalent-circuit packs with unequal strips and leads, simulated
   through a hover to see how they share; and the surge when packs at different voltages meet.
4. BEC 2 on a TI TPS54202 (datasheet: 4.5-28 V, 2 A, 500 kHz, SOT-23-6; R_thetaJA 118.6 C/W on
   the standard test board, 57.2 C/W on TI's evaluation board): junction temperature against
   R18 (<= 110 C at 45 C air). Efficiency ASSUMED from the datasheet's 12 V curve, less two
   points for 16.8 V in.
5. The harness: every wire on the drone side, its resistance and mass (insulation ASSUMED).
Writes results/parallel_share.csv and results/harness.csv.

    python3 power/distribution.py
"""
import math
import sys
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
import system as S  # noqa: E402

PM02 = dict(i_cont=60.0, i_burst=100.0, i_sense=120.0, lead_cont=30.0, lead_burst=60.0,
            v_mult=18.182, a_per_v=36.364, adc_v=3.3, adc_bits=12, r_shunt_path=1.0e-3)
TPS54202 = dict(theta_jedec=118.6, theta_evm=57.2, tj_max_rec=125.0)
R18_TJ, R18_AIR = 110.0, 45.0


def power_module():
    li = S.PACKS["liion2"]
    h = S.hover(li)
    i_h = h["i_tot"] + 6.0 / 0.9 / h["v_term"]
    lsb = PM02["adc_v"] / 2 ** PM02["adc_bits"]
    print("1. Power module PM02 V3 on RD-2 (Li-ion)")
    print(f"   hover {i_h:.1f} A ({i_h / PM02['lead_cont']:.0%} of its leads' 30 A continuous), "
          f"cap {S.I_CAP:.0f} A for <= 30 s ({S.I_CAP / PM02['lead_burst']:.0%} of the 60 A burst)")
    print(f"   heat in shunt and copper ({PM02['r_shunt_path'] * 1e3:.1f} mOhm): hover "
          f"{i_h ** 2 * PM02['r_shunt_path']:.2f} W, cap {S.I_CAP ** 2 * PM02['r_shunt_path']:.1f} W")
    print(f"   one ADC step ({PM02['adc_bits']}-bit, {PM02['adc_v']} V): "
          f"{lsb * PM02['v_mult'] * 1000:.1f} mV and {lsb * PM02['a_per_v'] * 1000:.0f} mA; "
          f"full scale {PM02['adc_v'] * PM02['v_mult']:.0f} V and "
          f"{PM02['adc_v'] * PM02['a_per_v']:.0f} A")
    t_h = 27.8 / 60
    for name, err in (("offset 0.1 A", 0.1 * t_h * 1000), ("scale 3 %", 0.03 * i_h * t_h * 1000)):
        print(f"   mAh error after 27.8 min, {name}: {err:.0f} mAh "
              f"({err / (li.q_ah * 1000):.1%} of {li.q_ah * 1000:.0f} mAh)")


def failsafes():
    li = S.PACKS["liion2"]
    print("\n2. Failsafes for two 4S1P P45B packs (R62 rewritten for Li-ion)")
    q = li.q_ah * 1000
    print(f"   BATT_CAPACITY {q:.0f} mAh (two packs x 4.2 Ah at RD-2's current; measure yours)")
    print(f"   BATT_LOW_MAH {0.2 * q:.0f} (RTL at 20 % left), BATT_CRT_MAH {0.1 * q:.0f} (land at 10 %)")
    for label, soc in (("BATT_LOW_VOLT (sag-compensated)", 0.20),
                       ("BATT_CRT_VOLT (sag-compensated)", 0.10),
                       ("BATT_ARM_VOLT (arm only above)", 0.90)):
        v = li.ocv(soc)
        print(f"   {label:34s} {v:5.2f} V  ({v / 4:.3f} V per cell, resting at {soc:.0%})")
    lp = S.PACKS["lipo5"]
    print(f"   compare the LiPo (R62): 20 % rests at {lp.ocv(0.2) / 4:.3f} V per cell, Li-ion at "
          f"{li.ocv(0.2) / 4:.3f}: LiPo thresholds would land a Li-ion drone half full")


def parallel():
    """Two packs, unequal: B is older (95 % capacity, 1.2 x resistance) and has worse strips."""
    print("\n3. Two packs in parallel")
    cell = S.P45B_CELL
    packs = [dict(name="A", q=4.20, rf=1.0, r_ext=0.006 + 0.002),
             dict(name="B", q=4.20 * 0.95, rf=1.2, r_ext=0.009 + 0.002)]
    p_load = S.endurance(S.PACKS["liion2"], p_extra=6.0 / 0.9)["p"]
    dt, t_end = 1.0, 27.8 * 60
    for pk in packs:
        pk.update(soc=1.0, v1=0.0, ah=0.0)
    rows = []
    for k in range(int(t_end / dt)):
        e, r = [], []
        for pk in packs:
            r0 = 4 * cell["r0"] * pk["rf"] * float(S.B.r_soc_factor(pk["soc"])) + pk["r_ext"]
            e.append(4 * float(cell["ocv"](pk["soc"])) - pk["v1"])
            r.append(r0)
        g = sum(1 / x for x in r)
        e_th = sum(ei / ri for ei, ri in zip(e, r)) / g          # Thevenin of the two packs
        r_th = 1 / g
        i_tot = (e_th - math.sqrt(e_th ** 2 - 4 * r_th * p_load)) / (2 * r_th)
        v = e_th - i_tot * r_th
        cur = [(ei - v) / ri for ei, ri in zip(e, r)]
        for pk, i in zip(packs, cur):
            pk["soc"] -= i * dt / 3600 / pk["q"]
            pk["ah"] += i * dt / 3600
            a1 = math.exp(-dt / cell["tau1"])
            pk["v1"] = pk["v1"] * a1 + i * 4 * cell["r1"] * pk["rf"] * (1 - a1)
        if k % 10 == 0:
            rows.append((k * dt / 60, cur[0], cur[1], packs[0]["soc"], packs[1]["soc"], v))
    S.write_csv("parallel_share.csv", ["t_min", "i_a", "i_b", "soc_a", "soc_b", "v_bus"], rows)
    first, last = rows[1], rows[-1]
    print(f"   start: A {first[1]:.2f} A, B {first[2]:.2f} A ({first[1] / (first[1] + first[2]):.1%}"
          f" from A); end: A {last[1]:.2f} A, B {last[2]:.2f} A")
    print(f"   after 27.8 min: A at {last[3]:.1%}, B at {last[4]:.1%} charge "
          f"(A gave {packs[0]['ah']:.2f} Ah, B {packs[1]['ah']:.2f} Ah)")
    r_loop = 2 * (4 * cell["r0"] + 0.008)
    for dv in (0.05, 0.2, 1.4):
        print(f"   packs {dv:.2f} V apart meet: {dv / r_loop:5.1f} A flows from one into the other")


def bec2():
    print("\n4. BEC 2 on a TPS54202: 5 V for the camera and gimbal")
    for i_out, eta in ((1.5, 0.90), (2.0, 0.88)):
        p_out = 5.0 * i_out
        loss = p_out * (1 / eta - 1)
        p_l = i_out ** 2 * 0.040                            # 15 uH inductor, 40 mOhm (ASSUMED)
        p_chip = loss - p_l
        for board, th in (("standard test board", TPS54202["theta_jedec"]),
                          ("TI evaluation board", TPS54202["theta_evm"])):
            tj = R18_AIR + p_chip * th
            ok = "meets R18" if tj <= R18_TJ else ("fails R18" if tj < 150 else
                                                    "fails R18, over 150 C absolute maximum")
            print(f"   {i_out:.1f} A, efficiency {eta:.0%}: chip {p_chip:.2f} W, {board:20s} "
                  f"({th:5.1f} C/W): T_j {tj:5.1f} C  {ok}")


def harness():
    """Drone-side wiring of RD-2 v3. Copper mass exact; silicone insulation ASSUMED."""
    def wire(awg, n, ln, runs):
        d_cu = S.elec.awg_diameter(awg)
        wall = 0.0005 if awg <= 18 else 0.00035
        cu = 8960 * S.elec.awg_area(awg)                                  # kg/m of copper
        ins = 1200 * math.pi / 4 * ((d_cu + 2 * wall) ** 2 - d_cu ** 2)   # kg/m of silicone
        loop = S.elec.r_per_m(awg) * ln * (2 if n == 2 else 1)
        return (cu + ins) * n * ln * runs, loop

    segs = [  # name, AWG, conductors, length per conductor (m), number of such runs
        ("Power module leads", 12, 2, 0.10, 1),
        ("Power module to PDB", 12, 2, 0.06, 1),
        ("ESC power leads", 18, 2, 0.15, 4),
        ("ESC signal + ground, twisted", 26, 2, 0.25, 4),
        ("BEC 2 in and out", 22, 2, 0.33, 1),
        ("Power module to FC (6-way)", 26, 6, 0.15, 1),
    ]
    print("\n5. Drone-side harness (in the 90 g budget for wiring, connectors and screws)")
    rows = []
    tot_m = 0.0
    for name, awg, n, ln, runs in segs:
        m, r = wire(awg, n, ln, runs)
        tot_m += m
        print(f"   {name:30s} {awg:2d} AWG {n} x {ln * 1000:3.0f} mm x {runs}: "
              f"{m * 1000:5.1f} g, loop {r * 1000:5.2f} mOhm")
        rows.append((name, awg, n, ln, runs, m * 1000, r * 1000))
    conn = [("XT60 socket on the power module", 1, 0.00225), ("XT30 pairs at the ESCs", 4, 0.0018),
            ("JST-GH and Dupont plugs", 10, 0.0003)]
    for name, k, g in conn:
        tot_m += k * g
        print(f"   {name:30s} {k} x {g * 1000:.2f} g")
        rows.append((name, 0, 0, 0, k, k * g * 1000, 0))
    print(f"   total {tot_m * 1000:.0f} g of wire and connectors; {90 - tot_m * 1000:.0f} g of the "
          f"90 g left for screws, ties, sleeving and heat-shrink")
    m_pl, r_pl = wire(12, 2, 0.06, 3)
    m_pl += 3 * 0.00225
    print(f"   parallel lead (two XT60 sockets, one plug, 3 x 60 mm of 12 AWG pairs): "
          f"{m_pl * 1000:.1f} g, counted with the packs (25 g allowed); each pack's path "
          f"{r_pl * 1000:.2f} mOhm")
    rows.append(("Parallel lead (with the packs)", 12, 2, 0.06, 3, m_pl * 1000, r_pl * 1000))
    S.write_csv("harness.csv", ["segment", "awg", "conductors", "length_m", "runs", "grams",
                                "mohm"], rows)


def main():
    power_module()
    failsafes()
    parallel()
    bec2()
    harness()


if __name__ == "__main__":
    main()

"""Lab 39.5: test equipment, used properly, on RD-2's bench.

1. The power module's current and voltage scales (R57, R75). A bench run at four currents;
   the flight controller's raw sensor voltage against a clamp meter (current) and a
   multimeter (voltage). A straight-line fit gives BATT_AMP_PERVLT and BATT_AMP_OFFSET as
   ArduPilot defines them: I = (V_sense - BATT_AMP_OFFSET) x BATT_AMP_PERVLT. The "true"
   module is a PM02 V3 that is 4 % off its datasheet: ASSUMED, the kind of spread real
   modules show. The readings are simulated with the meters' specified errors (seeded).
2. The thrust stand's load cell (5 kg cell, HX711 amplifier): calibration with known masses,
   loading up and then down, a straight-line fit, the residuals, and the uncertainty of one
   thrust reading at RD-2's hover thrust. Cell errors are typical datasheet values: ASSUMED.
3. A 10x probe on BEC 2's switch node (ngspice, spice/probe.cir): a 15 cm ground clip against
   a 5 mm ground spring. What the scope shows is not what the board does.
Writes results/instruments.json and results/probe.npz.

    nice -n 10 tools/venv/bin/python labs/ch39/instruments_lab.py
"""
import json
import math
import sys
from pathlib import Path

import numpy as np

HERE = Path(__file__).resolve().parent
ROOT = HERE.parents[1]
RES = HERE / "results"
sys.path.insert(0, str(ROOT / "labs" / "ch11" / "spice"))
import spice                                  # noqa: E402  Chapter 11's ngspice helper

RNG = np.random.default_rng(39)

# ---------------------------------------------------------------- 1 power module
DATASHEET = dict(volt_mult=18.182, amp_pervlt=36.364)      # Holybro PM02 V3
TRUE = dict(volt_mult=18.02, amp_pervlt=37.85, amp_offset=0.0123)   # this module: ASSUMED
ADC_LSB = 3.3 / 4096                                        # 12-bit, 3.3 V reference
CLAMP = dict(pct=0.02, counts=0.1)        # DC clamp meter: +-(2 % + 0.1 A), typical: ASSUMED
DMM_V = dict(pct=0.005, counts=0.02)      # multimeter, 20 V range: +-(0.5 % + 2 counts)
CURRENTS = [0.0, 5.0, 12.0, 20.0]        # A: off, idle props-on, hover-ish, a climb
V_PACK = 16.55                            # V, the pack's voltage on the bench


def adc(v):
    return np.round(v / ADC_LSB) * ADC_LSB


def power_module():
    pts = []
    for i_true in CURRENTS:
        v_sense = adc(i_true / TRUE["amp_pervlt"] + TRUE["amp_offset"]
                      + RNG.normal(0, 0.4e-3, 50)).mean()           # 50 samples averaged
        err = CLAMP["pct"] * i_true + CLAMP["counts"]
        i_ref = i_true + RNG.uniform(-err, err) if i_true > 0 else 0.0   # meter reads 0.0
        pts.append((v_sense, i_ref, i_true))
    v = np.array([p[0] for p in pts])
    i_ref = np.array([p[1] for p in pts])
    slope, icept = np.polyfit(v, i_ref, 1)            # I = slope V + icept
    amp_pervlt, amp_offset = slope, -icept / slope
    resid = i_ref - (slope * v + icept)
    # what the datasheet scale would have reported, and what the fit reports, at hover
    i_hover = 14.4
    v_h = i_hover / TRUE["amp_pervlt"] + TRUE["amp_offset"]
    rep_sheet = v_h * DATASHEET["amp_pervlt"]                         # offset 0, as shipped
    rep_cal = (v_h - amp_offset) * amp_pervlt
    t_min = 27.8
    mah = lambda i: i * t_min / 60 * 1000                             # noqa: E731
    # voltage: the multimeter on the XT60 against the flight controller's reading
    v_fc = adc(V_PACK / TRUE["volt_mult"]) * DATASHEET["volt_mult"]
    v_dmm = V_PACK + RNG.uniform(-1, 1) * (DMM_V["pct"] * V_PACK + DMM_V["counts"]) * 0.3
    new_mult = DATASHEET["volt_mult"] * v_dmm / v_fc
    return dict(points=[dict(v_sense=a, i_ref=b, i_true=c) for a, b, c in pts],
                amp_pervlt=amp_pervlt, amp_offset=amp_offset, resid_max=float(abs(resid).max()),
                true=TRUE, hover_true=i_hover, hover_datasheet=rep_sheet, hover_cal=rep_cal,
                mah_err_datasheet=mah(rep_sheet - i_hover), mah_err_cal=mah(rep_cal - i_hover),
                zero_datasheet=TRUE["amp_offset"] * DATASHEET["amp_pervlt"],
                at20_datasheet=(20 / TRUE["amp_pervlt"] + TRUE["amp_offset"])
                * DATASHEET["amp_pervlt"],
                mah_flight=mah(i_hover), v_pack=V_PACK, v_fc=v_fc, v_dmm=v_dmm,
                volt_mult_new=new_mult)


# ---------------------------------------------------------------- 2 load cell
CELL = dict(fs_g=5000.0, counts_per_g=430.0, offset=84_000, nonlin=0.0003, hyst=0.0002,
            noise_g=0.25)                     # typical 5 kg bar cell + HX711 at 10 Hz: ASSUMED
MASSES = [0, 200, 500, 1000, 2000, 1000, 500, 200, 0]     # g, up then down
MASS_UNC = 1.0                                # g, each test mass weighed on a kitchen scale
LAT, H = 28.6129, 216.0                       # Delhi (the book's home)


def local_g(lat=LAT, h=H):
    """International gravity formula (1980) with the free-air correction."""
    s = math.sin(math.radians(lat))
    s2 = math.sin(math.radians(2 * lat))
    return 9.780327 * (1 + 0.0053024 * s * s - 0.0000058 * s2 * s2) - 3.086e-6 * h


def load_cell():
    rows = []
    prev = 0.0
    for k, m in enumerate(MASSES):
        x = m / CELL["fs_g"]
        going_down = m < prev
        reading_g = (m + CELL["nonlin"] * CELL["fs_g"] * 4 * x * (1 - x)        # bow
                     + (CELL["hyst"] * CELL["fs_g"] * 4 * x * (1 - x) if going_down else 0)
                     + RNG.normal(0, CELL["noise_g"] / math.sqrt(20)))          # 20 averaged
        counts = CELL["offset"] + CELL["counts_per_g"] * reading_g
        rows.append(dict(mass=m, counts=counts, down=going_down))
        prev = m
    m = np.array([r["mass"] for r in rows], float)
    c = np.array([r["counts"] for r in rows])
    k_fit, off_fit = np.polyfit(m, c, 1)
    resid_g = (c - (k_fit * m + off_fit)) / k_fit
    g = local_g()
    hover_g = 4.652 / g * 1000                       # one rotor's hover thrust (Chapter 14)
    u_fit = float(np.sqrt(np.mean(resid_g ** 2)))
    u_mass = MASS_UNC / math.sqrt(3)
    u_noise = CELL["noise_g"] / math.sqrt(20)
    u_c = math.sqrt(u_fit ** 2 + u_mass ** 2 + u_noise ** 2)
    return dict(rows=rows, counts_per_g=k_fit, offset=off_fit, resid_g=resid_g.tolist(),
                resid_max_g=float(abs(resid_g).max()), g_local=g,
                g_error_pc=(9.80665 - g) / g * 100, hover_g=hover_g, u_fit=u_fit, u_mass=u_mass,
                u_noise=u_noise, u_c=u_c, U95_pc=2 * u_c / hover_g * 100)


# ---------------------------------------------------------------- 3 probe
def probe():
    out, arrays = {}, {}
    for name, lg in (("clip 15 cm", 150e-9), ("spring 5 mm", 5e-9)):
        d = spice.run(HERE / "spice" / "probe.cir", ["v(sw)", "v(scope)"], params={"LG": lg})
        t, vsw, vsc = d["time"], d["v(sw)"], d["v(scope)"]
        win = (t > 20e-9) & (t < 400e-9)
        ring = vsc[win]
        f_ring = 1 / (2 * math.pi * math.sqrt(lg * 12e-12))
        out[name] = dict(l_nh=lg * 1e9, peak_scope=float(ring.max()),
                         peak_node=float(vsw[win].max()),
                         overshoot_pc=float((ring.max() - 16.8) / 16.8 * 100),
                         f_ring_mhz=f_ring / 1e6)
        key = "clip" if "clip" in name else "spring"
        arrays[f"{key}_t"], arrays[f"{key}_sw"], arrays[f"{key}_scope"] = t, vsw, vsc
    return out, arrays


def main():
    RES.mkdir(exist_ok=True)
    pm = power_module()
    print("1. Power module calibration (four bench currents, clamp meter as reference)")
    for p in pm["points"]:
        print(f"   sensor {p['v_sense'] * 1000:7.2f} mV   clamp {p['i_ref']:6.2f} A   "
              f"(true {p['i_true']:5.2f} A)")
    print(f"   fit: BATT_AMP_PERVLT {pm['amp_pervlt']:.2f} A/V (true {TRUE['amp_pervlt']}), "
          f"BATT_AMP_OFFSET {pm['amp_offset']:.4f} V (true {TRUE['amp_offset']}); "
          f"largest residual {pm['resid_max']:.2f} A")
    print(f"   at a 14.4 A hover: datasheet scale reads {pm['hover_datasheet']:.2f} A, the fit "
          f"{pm['hover_cal']:.2f} A; over 27.8 min the mAh counter is off by "
          f"{pm['mah_err_datasheet']:.0f} and {pm['mah_err_cal']:.0f} mAh "
          f"(of {pm['mah_flight']:.0f})")
    print(f"   datasheet scale at 0 A reads {pm['zero_datasheet']:.2f} A, at 20 A "
          f"{pm['at20_datasheet']:.2f} A")
    print(f"   voltage: FC {pm['v_fc']:.3f} V, multimeter {pm['v_dmm']:.3f} V -> BATT_VOLT_MULT "
          f"{pm['volt_mult_new']:.3f}")
    lc = load_cell()
    print("\n2. Load cell calibration (5 kg cell, HX711)")
    for r, e in zip(lc["rows"], lc["resid_g"]):
        print(f"   {r['mass']:5.0f} g {'down' if r['down'] else 'up  '} {r['counts']:10.0f} counts "
              f"residual {e:+.2f} g")
    print(f"   fit {lc['counts_per_g']:.2f} counts/g; local g {lc['g_local']:.4f} m/s^2 "
          f"(9.80665 would be {lc['g_error_pc']:.2f} % off)")
    print(f"   one rotor at hover {lc['hover_g']:.0f} g: u(fit) {lc['u_fit']:.2f} g, u(masses) "
          f"{lc['u_mass']:.2f} g, u(noise) {lc['u_noise']:.2f} g -> U95 {lc['U95_pc']:.2f} %")
    pr, arrays = probe()
    print("\n3. Scope probe on the switch node (16.8 V edge, 4 ns)")
    for k, v in pr.items():
        print(f"   {k:12s} {v['l_nh']:5.0f} nH: scope peak {v['peak_scope']:5.1f} V "
              f"({v['overshoot_pc']:+.0f} %), node peak {v['peak_node']:.1f} V, ring "
              f"{v['f_ring_mhz']:.0f} MHz")
    (RES / "instruments.json").write_text(json.dumps(dict(power_module=pm, load_cell=lc,
                                                          probe=pr), indent=1))
    np.savez_compressed(RES / "probe.npz", **arrays)


if __name__ == "__main__":
    main()

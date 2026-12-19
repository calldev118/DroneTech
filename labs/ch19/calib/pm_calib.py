"""Calibrate the PM-19 voltage and current outputs for ArduPilot (Lab 19.4, Chapter 19).

    python3 labs/ch19/calib/pm_calib.py [readings.csv]   -> labs/ch19/results/pm_calib.json

ArduPilot's analog monitor (BATT_MONITOR 4) turns the two ADC voltages into volts and amps:
    battery volts = V_adc_v * BATT_VOLT_MULT
    battery amps  = (V_adc_i - BATT_AMP_OFFSET) * BATT_AMP_PERVLT
From the schematic: VOLT_MULT = (39k + 3.9k) / 3.9k = 11.0 and AMP_PERVLT = 1 / (0.5 mOhm x 100) = 20.0.
Real parts are a little off. This program fits the three parameters to bench readings.

WITHOUT a csv it uses SIMULATED readings: a made-up board whose shunt, amplifier and
divider sit inside their datasheet tolerances, plus ADC noise. They are an example of
the method, not a measurement. With your own board, write a csv with the columns
    kind,true,adc      (kind = V or I; true = meter reading in volts or amps; adc = FC reading in volts)
and pass it as the argument. Read 'adc' from BATT_VOLT / BATT_CURR with the nominal
parameters set, divided back: adc = volts / 11.0, adc = amps / 20.0 + 0.
"""
import csv
import json
import sys
from pathlib import Path

import numpy as np

OUT = Path(__file__).resolve().parents[1] / "results"
NOM_MULT, NOM_PERVLT, NOM_OFFSET = 11.0, 20.0, 0.0


def simulated_readings(seed=19):
    """One made-up board, inside the tolerances of its parts (all marked here)."""
    rng = np.random.default_rng(seed)
    shunt = 0.5e-3 * (1 + 0.006)          # BVR-Z-R0005 is +-1 %: this one is +0.6 %
    gain = 100 * (1 - 0.0012)             # INA240A3 gain error is +-0.20 % max: -0.12 %
    v_off = 18e-6 * 100 + 1.5e-3          # 18 uV input offset x 100, plus 1.5 mV ADC offset
    r4, r5 = 39e3 * (1 - 0.004), 3.9e3 * (1 + 0.005)   # 1 % resistors
    noise = 1.5e-3                        # ADC noise, volts rms (after averaging)
    amps = np.array([0, 2, 5, 10, 15, 20, 30, 40, 50, 60], float)
    volts = np.array([9.9, 11.1, 12.6, 13.3, 14.8, 15.6, 16.8])
    rows = [("I", a, a * shunt * gain + v_off + rng.normal(0, noise)) for a in amps]
    rows += [("V", v, v * r5 / (r4 + r5) + rng.normal(0, noise)) for v in volts]
    truth = {"VOLT_MULT": (r4 + r5) / r5, "AMP_PERVLT": 1 / (shunt * gain), "AMP_OFFSET": v_off}
    return rows, truth


def read_csv(path):
    with open(path, newline="") as f:
        return [(r["kind"].strip().upper(), float(r["true"]), float(r["adc"])) for r in csv.DictReader(f)]


def fit(rows):
    vi = np.array([(t, a) for k, t, a in rows if k == "V"])
    ii = np.array([(t, a) for k, t, a in rows if k == "I"])
    # volts: a line through the origin, V = mult * adc
    mult = float((vi[:, 0] * vi[:, 1]).sum() / (vi[:, 1] ** 2).sum())
    # amps: adc = offset + amps / pervlt  (straight line, least squares)
    slope, offset = np.polyfit(ii[:, 0], ii[:, 1], 1)
    return {"VOLT_MULT": mult, "AMP_PERVLT": float(1 / slope), "AMP_OFFSET": float(offset)}, vi, ii


def main():
    simulated = len(sys.argv) < 2
    rows, truth = simulated_readings() if simulated else (read_csv(sys.argv[1]), None)
    p, vi, ii = fit(rows)
    amps_nom = (ii[:, 1] - NOM_OFFSET) * NOM_PERVLT
    amps_cal = (ii[:, 1] - p["AMP_OFFSET"]) * p["AMP_PERVLT"]
    volts_nom = vi[:, 1] * NOM_MULT
    volts_cal = vi[:, 1] * p["VOLT_MULT"]
    # what the error means for a flight: 15 min at 25 A average
    mah_true = 25 * 15 / 60 * 1000
    k_nom = (25 * 1 / (truth["AMP_PERVLT"] if truth else p["AMP_PERVLT"]) +
             (truth["AMP_OFFSET"] if truth else p["AMP_OFFSET"])) * NOM_PERVLT / 25
    r = {"simulated": simulated, "fit": p, "truth": truth,
         "amps": ii[:, 0].tolist(), "amps_err_nominal": (amps_nom - ii[:, 0]).tolist(),
         "amps_err_cal": (amps_cal - ii[:, 0]).tolist(),
         "volts": vi[:, 0].tolist(), "volts_err_nominal": (volts_nom - vi[:, 0]).tolist(),
         "volts_err_cal": (volts_cal - vi[:, 0]).tolist(),
         "mah_flight_true": mah_true, "mah_flight_nominal": mah_true * k_nom}
    OUT.mkdir(exist_ok=True)
    (OUT / "pm_calib.json").write_text(json.dumps(r, indent=1))
    tag = "SIMULATED readings (example only)" if simulated else sys.argv[1]
    print(tag)
    for k, v in p.items():
        t = f"   truth {truth[k]:.4f}" if truth else ""
        print(f"  BATT_{k:11s} {v:9.4f}{t}")
    print(f"  current error, nominal params: {np.abs(r['amps_err_nominal']).max():.2f} A max"
          f" -> calibrated {np.abs(r['amps_err_cal']).max():.2f} A")
    print(f"  voltage error, nominal: {np.abs(r['volts_err_nominal']).max() * 1e3:.0f} mV max"
          f" -> calibrated {np.abs(r['volts_err_cal']).max() * 1e3:.0f} mV")
    print(f"  15 min at 25 A: true {mah_true:.0f} mAh, nominal params say {r['mah_flight_nominal']:.0f} mAh")


if __name__ == "__main__":
    main()

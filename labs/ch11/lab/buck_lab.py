"""Lab 11.1: a buck converter in SPICE, in Python and on the bench.

  1  ngspice runs spice/buck.cir (LM2596-class module, 12 V in, 5 V out) at four loads
  2  the Python model (regulators/buck_model.py) predicts the same quantities
  3  if you have measured your own module, put the numbers in my_measurements.csv
     (copy measurements_template.csv) and they are printed beside the predictions

Run:  python3 buck_lab.py            (needs ngspice: see labs/ch11/README.md)
"""
import csv
import sys
from pathlib import Path

import numpy as np

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE.parent / "spice"))
sys.path.insert(0, str(HERE.parent / "regulators"))
from buck_model import Buck  # noqa: E402
from spice import run  # noqa: E402

LOADS = (0.5, 1.0, 2.0, 3.0)
VIN = 12.0


def tmean(t, x):
    return np.trapezoid(x, t) / (t[-1] - t[0])


def spice_point(io, vin=VIN, periods=20):
    """Steady state of buck.cir with the duty the Python model gives for 5.0 V."""
    b = Buck(vin=vin, rload=5.0 / io)
    duty = b.set_duty_for(5.0)
    T = 1 / b.fsw
    d = run("buck.cir", ["v(out)", "i(l1)", "i(vsrc)", "v(sw)"],
            params={"VIN": vin, "DUTY": duty, "RLOAD": 5.0 / io},
            tran=f".tran 20n 20m {20e-3 - periods*T:.9f} 20n UIC")
    t = d["time"]
    vout, il, iin = d["v(out)"], d["i(l1)"], -d["i(vsrc)"]
    pin = vin * tmean(t, iin)
    pout = tmean(t, vout ** 2) / (5.0 / io)
    return dict(b=b, duty=duty, vout=tmean(t, vout), vpp=np.ptp(vout), ipp=np.ptp(il),
                pin=pin, pout=pout, eta=pout / pin, data=d)


def read_measurements(path):
    rows = []
    with open(path, newline="") as f:
        for r in csv.DictReader(row for row in f if not row.startswith("#")):
            try:
                rows.append({k: float(v) for k, v in r.items() if v not in ("", None)})
            except ValueError:
                pass
    return rows


def main():
    print(__doc__.split("\n\n")[0])
    print(f"\n{'load':>5} | {'duty':>6} | {'Vout (V)':>17} | {'V ripple (mV)':>17} | "
          f"{'I ripple (A)':>15} | {'efficiency (%)':>27}")
    print(f"{'(A)':>5} | {'':>6} | {'SPICE':>8} {'Python':>8} | {'SPICE':>8} {'Python':>8} | "
          f"{'SPICE':>7} {'Python':>7} | {'SPICE':>8} {'Py same':>8} {'Py all':>8}")
    for io in LOADS:
        s = spice_point(io)
        b = s["b"]
        w = b.steady_waveforms()
        loss, pout, eta_all = b.losses(5.0)
        same = sum(v for k, v in loss.items() if k not in ("switching edges", "controller"))
        eta_same = pout / (pout + same)
        print(f"{io:5.1f} | {s['duty']:6.4f} | {s['vout']:8.3f} {w['vout'].mean():8.3f} | "
              f"{s['vpp']*1e3:8.0f} {np.ptp(w['vout'])*1e3:8.0f} | {s['ipp']:7.3f} "
              f"{np.ptp(w['il']):7.3f} | {s['eta']*100:8.1f} {eta_same*100:8.1f} "
              f"{eta_all*100:8.1f}")
    print("\n'Py same' leaves out what SPICE's ideal switch leaves out (switching edges and the"
          "\ncontroller's own current); 'Py all' includes them: that is the prediction for the"
          "\nbench.")
    mine = HERE / "my_measurements.csv"
    if mine.exists():
        print(f"\nYour measurements ({mine.name}):")
        for r in read_measurements(mine):
            vin, iin, vout, iout = r["vin_V"], r["iin_A"], r["vout_V"], r["iout_A"]
            b = Buck(vin=vin, rload=vout / iout)
            b.set_duty_for(vout)
            eta_p = b.losses(vout)[2]
            print(f"   {iout:4.2f} A: measured {vout*iout/(vin*iin)*100:5.1f} %, "
                  f"predicted {eta_p*100:5.1f} %"
                  + (f"; ripple {r['vpp_mV']:.0f} mV" if "vpp_mV" in r else ""))
    else:
        print("\nNo my_measurements.csv yet: copy measurements_template.csv and fill it in.")


if __name__ == "__main__":
    main()

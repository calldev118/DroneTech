"""Section 21.9: check this chapter's own small functions against the standard tools.

python-control (pip install control) and SciPy do everything Chapter 21 does in a line each;
the book's own code (ctl.py, filters/biquad.py, locus/root_locus.py) exists so you can see
inside. This script runs both and prints PASS/FAIL for each pair.
Run: python labs/ch21/check_tools.py
"""
import math
import sys
from pathlib import Path

import control as ct
import numpy as np
from scipy import signal

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))
sys.path.insert(0, str(HERE / "locus"))
import ctl  # noqa: E402
from filters.biquad import LowPass2p, Notch  # noqa: E402
from root_locus import crossing  # noqa: E402

results = []


def check(name, ours, theirs, tol):
    ok = abs(ours - theirs) <= tol * max(1.0, abs(theirs))
    results.append(ok)
    print(f"{'PASS' if ok else 'FAIL'}  {name:44s} ours {ours:12.6g}  tool {theirs:12.6g}")


# 1. margins of the rate loop (delay as a 6th-order Pade for python-control)
L, *_ = ctl.rate_loop()
m = ctl.margins(L, ctl.loop_delay())
num, den = ct.pade(ctl.loop_delay(), 6)
gm, pm, wg, wc = ct.margin(ct.tf(*L) * ct.tf(num, den))
check("crossover wc (rad/s)", m["wc"], wc, 1e-3)
check("phase margin (deg)", m["pm"], pm, 1e-3)
check("gain margin (dB)", m["gm_db"], 20 * math.log10(gm), 1e-3)
check("phase crossover (rad/s)", m["w180"], wg, 1e-3)

# 2. step response measures of a second-order system
t = np.linspace(0, 12, 12001)
zeta, wn = 0.4, 1.0
y = ctl.step(([wn * wn], [1, 2 * zeta * wn, wn * wn]), t)
ours = ctl.step_info(t, y, final=1.0)
info = ct.step_info(ct.tf([wn * wn], [1, 2 * zeta * wn, wn * wn]), T=t)
check("overshoot (%)", ours["overshoot"], info["Overshoot"], 1e-3)
check("rise time 10-90 % (s)", ours["rise"], info["RiseTime"], 2e-3)
check("settling time 2 % (s)", ours["settle"], info["SettlingTime"], 2e-3)
check("formula: overshoot exp(-zeta pi/sqrt(1-z^2))",
      100 * math.exp(-zeta * math.pi / math.sqrt(1 - zeta ** 2)), info["Overshoot"], 1e-3)

# 3. stability limit of angle-only P: bisection on the roots vs Routh's formula
J, a, tau = ctl.J, ctl.A_DAMP, ctl.TAU_M
k_num = crossing(np.array([1 / J]), np.polymul([1, a, 0], [tau, 1]))
check("angle-only P limit (N m/rad)", k_num, J * a * (1 + a * tau) / tau, 1e-6)

# 4. the gyro biquad against SciPy's Butterworth by the bilinear transform with pre-warp
fs, fc = 8000.0, 20.0
b, a2 = signal.butter(2, fc, fs=fs)
lp = LowPass2p(fs, fc)
bo, ao = lp.coeffs()
check("biquad b0", bo[0], b[0], 1e-9)
check("biquad a1", ao[1], a2[1], 1e-9)
check("biquad a2", ao[2], a2[2], 1e-9)
# 5. the notch: depth at the centre frequency equals the attenuation asked for
n = Notch(fs, 171.7, 40.0, 40.0)
_, h = signal.freqz(*n.coeffs(), worN=[171.7], fs=fs)
check("notch depth at centre (dB)", 20 * math.log10(abs(h[0])), -40.0, 1e-6)

# 6. discretising the motor lag: z = exp(sT), python-control's ZOH agrees
T = 1 / 400
dsys = ct.sample_system(ct.tf([1], [tau, 1]), T, method="zoh")
check("motor pole in z at 400 Hz", float(np.real(ct.poles(dsys)[0])), math.exp(-T / tau), 1e-9)

print(f"\n{sum(results)} of {len(results)} checks pass")
sys.exit(0 if all(results) else 1)

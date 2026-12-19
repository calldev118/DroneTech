"""RD-2's roll axis on a one-degree-of-freedom rig: the plant every Chapter 21 lab controls.

The rig: RD-2 sits on a horizontal bearing along its x axis, through its centre of gravity, so
it can only roll. The bearing carries the weight; the motors run at hover throttle, so motor
lag, thrust and roll authority are exactly those of hover (Chapter 20). A pivot a distance d
BELOW the CG turns the rig into an inverted pendulum (the stick on your palm, Section 21.4).

Every number comes from Chapter 20's model (labs/ch20/rd2model.py):
  J       roll inertia Ixx about the CG                         (computed, Ch 10 CAD + Ch 14)
  b       roll damping of the rotors: a rotor moving down meets air coming up and makes more
          thrust, so 4 x dT/dV x y^2 opposes the roll rate        (computed, Section 20.3)
  tau_m   motor time constant at hover                          (computed, Section 20.3)
  L_max   roll moment available at hover                        (computed, Section 20.4)
Units: SI (N m, rad, rad/s, s). Transfer functions are kept as numpy polynomial pairs
(num, den) in powers of s, highest first, so you can see every coefficient.
"""
import math
import sys
from pathlib import Path

import numpy as np
from scipy import signal

HERE = Path(__file__).resolve().parent
RESULTS = HERE / "results"
sys.path.insert(0, str(HERE.parent / "ch20"))
import rd2model as RD  # noqa: E402

# ---------------------------------------------------------------- the plant
J = RD.IXX                                            # 0.01491 kg m^2
ARM_Y = RD.R_ARM * math.sin(math.radians(45))         # 0.1591 m, rotor y from the roll axis
B_ROT = 4 * RD.DTDV_HOVER * ARM_Y ** 2                # 0.0224 N m per rad/s: rotor damping
A_DAMP = B_ROT / J                                    # 1.50 1/s: the body's own roll pole
TAU_M = RD.TAU_MOTOR                                  # 0.0858 s: motor lag
L_MAX = 2.645                                         # N m: roll authority at hover (Ch 20)
T_FULL = 9.936                                        # N: one rotor at full duty (Ch 20)
AP_ROLL_UNIT = 4 * 0.5 * T_FULL * ARM_Y               # 3.16 N m = ArduPilot roll output 1.0
M_G = RD.MASS * RD.G                                  # 18.61 N
ESC_DELAY = 0.001                                     # s: DShot frame + ESC update (ASSUMED)

# hidden "truth" of Lab 20.3, for robustness checks: inertia 12 % higher, motors 20 % slower
# (103 ms measured in Lab 20.3), ESC delay 3 ms
TRUTH = dict(J=1.12 * J, tau_m=0.1033, esc_delay=0.003)

# ---------------------------------------------------------------- the starting design
GAINS = dict(kp=0.30,       # N m per rad/s of rate error
             ki=0.30,       # N m per rad of integrated rate error
             kd=0.010,      # N m per rad/s^2 (D on the measured rate)
             d_hz=20.0,     # D-term low-pass, like ATC_RAT_RLL_FLTD / IMU_DGYRO_CUTOFF
             gyro_hz=20.0,  # gyro low-pass, 2nd-order, like INS_GYRO_FILTER
             k_ang=4.5,     # rad/s per rad of angle error, ArduPilot's ATC_ANG_RLL_P default
             i_max=0.8,     # N m: integrator clamp (anti-windup)
             rate_max=math.radians(360))  # rad/s: largest rate the angle loop may ask for
LOOP_HZ = 400.0             # ArduPilot Copter SCHED_LOOP_RATE default; PX4 IMU_GYRO_RATEMAX 400


# ---------------------------------------------------------------- polynomial helpers
def tf_mul(*tfs):
    num, den = np.array([1.0]), np.array([1.0])
    for n, d in tfs:
        num, den = np.polymul(num, n), np.polymul(den, d)
    return num, den


def tf_add(a, b):
    (n1, d1), (n2, d2) = a, b
    return np.polyadd(np.polymul(n1, d2), np.polymul(n2, d1)), np.polymul(d1, d2)


def feedback(fwd, back=(np.array([1.0]), np.array([1.0]))):
    """fwd / (1 + fwd * back), negative feedback."""
    (n1, d1), (n2, d2) = fwd, back
    num = np.polymul(n1, d2)
    den = np.polyadd(np.polymul(d1, d2), np.polymul(n1, n2))
    return num, den


def freqresp(tf, w, delay=0.0):
    """Complex response at angular frequencies w; a pure delay multiplies by exp(-j w T)."""
    num, den = tf
    s = 1j * np.asarray(w, dtype=float)
    return np.polyval(num, s) / np.polyval(den, s) * np.exp(-s * delay)


# ---------------------------------------------------------------- building blocks
def plant_rate(j=J, tau_m=TAU_M, b=B_ROT, mgd=0.0):
    """Roll rate p (rad/s) per commanded moment L (N m). With mgd > 0 (pivot below the CG by
    d) gravity pushes the drone over: J s^2 phi = L_act - b s phi + m g d phi."""
    if mgd == 0.0:
        return np.array([1.0 / j]), np.polymul([1.0, b / j], [tau_m, 1.0])
    # p = s phi:  phi/L = 1/(J s^2 + b s - mgd), so p/L = s/(...)
    return np.array([1.0 / j, 0.0]), np.polymul([1.0, b / j, -mgd / j], [tau_m, 1.0])


def integrator():
    return np.array([1.0]), np.array([1.0, 0.0])


def butter2(fc_hz):
    """2nd-order Butterworth low-pass (the gyro filter), continuous form."""
    w = 2 * math.pi * fc_hz
    return np.array([w * w]), np.array([1.0, math.sqrt(2) * w, w * w])


def lowpass1(fc_hz):
    w = 2 * math.pi * fc_hz
    return np.array([w]), np.array([1.0, w])


def pid(kp, ki, kd, d_hz):
    """kp + ki/s + kd s w/(s + w): a PID with a first-order filter on the D term."""
    w = 2 * math.pi * d_hz
    # common denominator s (s + w)
    num = np.polyadd(np.polyadd(kp * np.array([1.0, w, 0.0]), ki * np.array([1.0, w])),
                     kd * w * np.array([1.0, 0.0, 0.0]))
    return num, np.array([1.0, w, 0.0])


def loop_delay(loop_hz=LOOP_HZ, esc=ESC_DELAY):
    """Pure delay from gyro sample to propeller: half a sample (zero-order hold), one sample
    (the output goes out at the next tick in our rig code) and the ESC."""
    return 1.5 / loop_hz + esc


def rate_loop(g=GAINS, j=J, tau_m=TAU_M, mgd=0.0):
    """Open rate loop L(s) without the delay: C(s) P(s) F_gyro(s). Returns (tf, C, P, F)."""
    C = pid(g["kp"], g["ki"], g["kd"], g["d_hz"])
    P = plant_rate(j, tau_m, mgd=mgd)
    F = butter2(g["gyro_hz"])
    return tf_mul(C, P, F), C, P, F


# ---------------------------------------------------------------- margins on a grid
def margins(tf, delay=0.0, w=None):
    """Gain crossover wc, phase margin (deg), phase crossover w180, gain margin (dB) and delay
    margin (s) of an open loop, found on a dense log grid (no Pade approximation needed)."""
    if w is None:
        w = np.logspace(-2, 4, 200001)
    h = freqresp(tf, w, delay)
    mag = np.abs(h)
    ph = np.unwrap(np.angle(h))
    out = dict(wc=np.nan, pm=np.nan, w180=np.nan, gm_db=np.inf, delay_margin=np.nan)
    i = np.where((mag[:-1] >= 1) & (mag[1:] < 1))[0]
    if len(i):
        k = i[0]
        out["wc"] = float(w[k])
        out["pm"] = float(math.degrees(ph[k]) + 180.0)
        out["delay_margin"] = float(math.radians(out["pm"]) / w[k])
    # phase crossings of -180 deg (+ k 360)
    z = (ph + math.pi) / (2 * math.pi)
    j = np.where(np.floor(z[:-1]) != np.floor(z[1:]))[0]
    for k in j:
        if w[k] > (out["wc"] if np.isfinite(out["wc"]) else 0) * 0.999:
            out["w180"] = float(w[k])
            out["gm_db"] = float(-20 * math.log10(mag[k]))
            break
    return out


def step(tf, t, delay=0.0):
    """Unit-step response of a rational tf with an optional pure delay (shifts the output)."""
    num, den = tf
    _, y = signal.step(signal.lti(num, den), T=t)
    if delay > 0:
        y = np.interp(t - delay, t, y, left=0.0)
    return y


def step_info(t, y, final=None, band=0.02):
    """Rise time 10-90 %, overshoot %, settling time (2 % band) and peak time."""
    yf = y[-1] if final is None else final
    t10 = t[np.argmax(y >= 0.1 * yf)]
    t90 = t[np.argmax(y >= 0.9 * yf)]
    k = int(np.argmax(y))
    out_band = np.where(np.abs(y - yf) > band * abs(yf))[0]
    ts = t[out_band[-1] + 1] if len(out_band) and out_band[-1] + 1 < len(t) else t[0]
    return dict(rise=float(t90 - t10), overshoot=float(max(0.0, (y[k] - yf) / yf * 100)),
                settle=float(ts), peak_t=float(t[k]))


def summary():
    lines = [
        f"RD-2 roll on the 1-DOF rig: J {J:.5f} kg m^2, rotor lever {ARM_Y * 1000:.1f} mm",
        f"  rotor roll damping b {B_ROT:.4f} N m s  -> body pole a = b/J = {A_DAMP:.3f} 1/s",
        f"  motor lag tau {TAU_M * 1000:.1f} ms -> pole {1 / TAU_M:.2f} rad/s;"
        f" authority {L_MAX:.2f} N m -> {L_MAX / J:.0f} rad/s^2",
        f"  1/J = {1 / J:.2f} rad/s^2 per N m; ArduPilot roll output 1.0 = {AP_ROLL_UNIT:.3f} N m",
        f"  loop {LOOP_HZ:.0f} Hz, delay {loop_delay() * 1000:.2f} ms (1.5 samples + ESC)",
    ]
    return "\n".join(lines)


if __name__ == "__main__":
    print(summary())
    L, *_ = rate_loop()
    m = margins(L, loop_delay())
    print(f"starting design: wc {m['wc']:.2f} rad/s ({m['wc'] / 2 / math.pi:.2f} Hz),"
          f" PM {m['pm']:.1f} deg, GM {m['gm_db']:.1f} dB at {m['w180']:.1f} rad/s,"
          f" delay margin {m['delay_margin'] * 1000:.1f} ms")

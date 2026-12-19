"""RD-2's flight-controller settings, in ArduPilot's names and units, and what they mean in SI.

Defaults are ArduCopter 4.7's own (read in tools/sitl/ardupilot; see the chapter's README for
the file and line of each). RD2 overrides them where RD-2 needs other values; Chapter 23 works
out each one. Physical numbers come from Chapter 20's model (labs/ch20/rd2model.py).
"""
import math
import sys
from pathlib import Path

import numpy as np

HERE = Path(__file__).resolve().parent
LABS = HERE.parents[1]
sys.path.insert(0, str(LABS / "ch20"))
import rd2model as RD                      # noqa: E402
from quadsim import model as MD            # noqa: E402

# ---------------------------------------------------------------- ArduCopter 4.7 defaults
AP_DEFAULTS = dict(
    ATC_RAT_RLL_P=0.135, ATC_RAT_RLL_I=0.135, ATC_RAT_RLL_D=0.0036, ATC_RAT_RLL_IMAX=0.5,
    ATC_RAT_RLL_FF=0.0, ATC_RAT_RLL_FLTT=20.0, ATC_RAT_RLL_FLTE=0.0, ATC_RAT_RLL_FLTD=20.0,
    ATC_RAT_RLL_SMAX=0.0,
    ATC_RAT_PIT_P=0.135, ATC_RAT_PIT_I=0.135, ATC_RAT_PIT_D=0.0036, ATC_RAT_PIT_IMAX=0.5,
    ATC_RAT_PIT_FF=0.0, ATC_RAT_PIT_FLTT=20.0, ATC_RAT_PIT_FLTE=0.0, ATC_RAT_PIT_FLTD=20.0,
    ATC_RAT_PIT_SMAX=0.0,
    ATC_RAT_YAW_P=0.18, ATC_RAT_YAW_I=0.018, ATC_RAT_YAW_D=0.0, ATC_RAT_YAW_IMAX=0.5,
    ATC_RAT_YAW_FF=0.0, ATC_RAT_YAW_FLTT=20.0, ATC_RAT_YAW_FLTE=2.5, ATC_RAT_YAW_FLTD=20.0,
    ATC_RAT_YAW_SMAX=0.0,
    ATC_ANG_RLL_P=4.5, ATC_ANG_PIT_P=4.5, ATC_ANG_YAW_P=4.5,
    ATC_ACC_R_MAX=1100.0, ATC_ACC_P_MAX=1100.0, ATC_ACC_Y_MAX=270.0,     # deg/s/s
    ATC_INPUT_TC=0.10, ATC_RATE_FF_ENAB=1, ATC_ANGLE_MAX=30.0,           # s, -, deg
    ATC_THR_MIX_MIN=0.1, ATC_THR_MIX_MAX=0.5, ATC_THR_MIX_MAN=0.1,
    MOT_THST_EXPO=0.65, MOT_SPIN_MIN=0.15, MOT_SPIN_MAX=0.95, MOT_THST_HOVER=0.35,
    MOT_BAT_VOLT_MAX=0.0, MOT_BAT_VOLT_MIN=0.0, MOT_YAW_HEADROOM=200, MOT_SPOOL_TIME=0.5,
    AIRMODE=False,
    PSC_NE_POS_P=1.0, PSC_NE_VEL_P=2.0, PSC_NE_VEL_I=1.0, PSC_NE_VEL_D=0.25,
    PSC_NE_VEL_IMAX=10.0, PSC_NE_VEL_FLTE=5.0, PSC_NE_VEL_FLTD=5.0,
    PSC_D_POS_P=1.0, PSC_D_VEL_P=5.0, PSC_D_VEL_I=0.0, PSC_D_VEL_IMAX=10.0,
    PSC_D_ACC_P=0.05, PSC_D_ACC_I=0.1, PSC_D_ACC_D=0.0, PSC_D_ACC_IMAX=0.8,
    PSC_D_ACC_FLTE=20.0, PSC_NE_JERK=5.0, PSC_D_JERK=5.0,
    WP_SPD=5.0, WP_ACC=2.5, PILOT_SPD_UP=2.5, PILOT_ACC_Z=2.5,
    INS_GYRO_FILTER=20.0, INS_HNTCH_ENABLE=0, INS_HNTCH_FREQ=80.0, INS_HNTCH_BW=40.0,
    INS_HNTCH_ATT=40.0, INS_HNTCH_HMNCS=3, SCHED_LOOP_RATE=400,
)

V_FULL, V_EMPTY = 4 * 4.2, 4 * 3.3        # 4S Li-ion: what MOT_BAT_VOLT_MAX/MIN should be


# ---------------------------------------------------------------- RD-2's real thrust curve
def steady_speed(P, u, n=4):
    """Rotor speed (rad/s) with all motors at duty u, from Chapter 20's motor model with the
    battery's open-circuit voltage P.v_ocv (vectorised bisection)."""
    u = np.atleast_1d(np.asarray(u, float))
    lo = np.zeros_like(u)
    hi = u * P.v_ocv * RD.KV_RAD + 1.0
    for _ in range(60):
        w = 0.5 * (lo + hi)
        e = w / RD.KV_RAD
        r = P.r_motor + P.k_comm * w
        v_bus = (P.v_ocv + P.r_supply * n * u * e / r) / (1 + P.r_supply * n * u * u / r)
        i = (u * v_bus - e) / r
        torque = P.kt * (i - P.i0 * np.tanh(w / 20.0)) - P.k_q * w * w
        lo = np.where(torque > 0, w, lo)
        hi = np.where(torque > 0, hi, w)
    return 0.5 * (lo + hi)


def steady_thrust(u, v_ocv=V_FULL):
    P = MD.Params(v_ocv=v_ocv)
    w = steady_speed(P, u)
    return P.k_t * w * w


def fit_expo(spin_min=0.15, spin_max=0.95, v=V_FULL, n=200):
    """MOT_THST_EXPO that best matches thrust share = (1-e) a + e a^2 at battery voltage v."""
    a = np.linspace(0, 1, n)
    u = spin_min + (spin_max - spin_min) * a
    t = steady_thrust(u, v)
    t_ref = steady_thrust(np.array([spin_max]), V_FULL)[0]
    y = t / t_ref
    # least squares for e in y ~ s * ((1-e) a + e a^2) with s = lift share at this voltage
    A = np.column_stack([a, a * a])
    c, *_ = np.linalg.lstsq(A, y, rcond=None)
    e = c[1] / (c[0] + c[1])
    return float(e), a, y, float(t_ref)


def summary():
    e, a, y, t_ref = fit_expo()
    hover = RD.T_HOVER / t_ref
    return dict(expo=e, t_ref=t_ref, hover_share=hover)


if __name__ == "__main__":
    for v in (V_FULL, RD.V_OCV, V_EMPTY):
        e, a, y, t_ref = fit_expo(v=v)
        print(f"V {v:5.2f}: expo {e:.3f}, thrust share at a=1 {y[-1]:.3f} "
              f"(T_ref {t_ref:.2f} N at {V_FULL} V)")
    s = summary()
    print(f"hover thrust share at full battery {s['hover_share']:.3f}")

"""Section 23.6 and Lab 23.2: gyro vibration, the low-pass filter and the harmonic notch.

RD-2 hovers for 2 s, then flies a 5 m position step (so the four motors run at different
speeds), with the gyro model of rd2fc.sensors (noise + rotor-frequency and blade-passage
vibration, ASSUMED sizes from Chapter 21). The simulation runs at 2 kHz, like a gyro feeding
ArduPilot's filters. Four gyro filter set-ups:
  lpf20      INS_GYRO_FILTER 20 Hz, no notch (ArduCopter's default)
  lpf40      40 Hz, no notch
  fixed40    40 Hz + a notch fixed at the hover rotor frequency and its 2nd harmonic
             (INS_HNTCH_MODE 0 or 1 in a steady hover)
  rpm40      40 Hz + per-motor notches that follow each motor's rpm (ESC telemetry,
             INS_HNTCH_MODE 3, INS_HNTCH_OPTS per-motor)
For each: spectra of the raw and filtered roll gyro, motor-command noise, D-term noise, the
phase each filter costs at the rate loop's crossover, and the phase margin (Chapter 21 tools).
Run: python labs/ch23/filters/filter_lab.py   (about 3 minutes) -> results/filters.json/.npz
"""
import math
import sys
from pathlib import Path

import numpy as np
from scipy import signal

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE.parent))
sys.path.insert(0, str(HERE.parents[1] / "ch21"))
import fcl  # noqa: E402
import ctl  # noqa: E402
from filters.biquad import LowPass2p, Notch, response  # noqa: E402
from rd2fc import fc as FC  # noqa: E402

RD2 = fcl.RD2_RATE
DT = fcl.DT_FAST
FS = 1.0 / DT
F_ROT = fcl.RD.W_HOVER / (2 * math.pi)
WC = 15.5                                    # rad/s, rate-loop crossover with RD-2's gains
SETUPS = {"lpf20": (20.0, None), "lpf40": (40.0, None),
          "fixed40": (40.0, ("fixed", F_ROT)), "rpm40": (40.0, "rpm")}


class Recorder:
    """Wraps the flight controller to keep the raw and filtered gyro at the sensor rate."""

    def __init__(self, fc):
        self.fc, self.dt = fc, fc.dt
        self.raw, self.filt = [], []
        self.log = fc.log

    def __call__(self, t, x, sp):
        u = self.fc(t, x, sp)
        self.raw.append(self.fc.raw.copy())
        self.filt.append(self.fc.g_f.copy())
        return u


def chain_phase(lpf_hz, notch_f, f_hz):
    """Phase (deg) of the gyro filter chain at f_hz: LPF and, if given, notches at notch_f
    and 2 notch_f (40 dB deep, bandwidth half the centre frequency)."""
    ph = response(LowPass2p(FS, lpf_hz), [f_hz], FS)[1][0]
    if notch_f:
        for h in (1, 2):
            ph += response(Notch(FS, h * notch_f, h * notch_f * 0.5, 40.0), [f_hz], FS)[1][0]
    return float(ph)


def main():
    out, arr = {}, {}
    p0 = np.array([0.0, 0.0, -10.0])
    sp = lambda t: {"mode": "pos", "pos": p0 + [5.0 if t >= 2.0 else 0.0, 0, 0]}  # noqa: E731
    for name, (lpf, notch) in SETUPS.items():
        prm = fcl.params(**dict(RD2, INS_GYRO_FILTER=lpf))
        fc = FC.FlightController(prm, DT, vib=1.0, notch=notch, seed=23)
        rec = Recorder(fc)
        log = fcl.SM.Sim(fcl.MD.Params(), x0=fcl.MD.state0(p0), dt=DT).run(6.0, rec, sp,
                                                                             log_every=5)
        L = fc.fc_log()
        raw, filt = np.array(rec.raw), np.array(rec.filt)
        t = np.arange(len(raw)) * DT
        hov = (t > 0.5) & (t < 2.0)
        man = (t > 2.0) & (t < 4.0)
        f, p_raw = signal.welch(raw[hov, 0], FS, nperseg=1024)
        _, p_f = signal.welch(filt[hov, 0], FS, nperseg=1024)
        _, p_fm = signal.welch(filt[man, 0], FS, nperseg=1024)
        arr["f"] = f
        arr[f"{name}_raw"], arr[f"{name}_filt"], arr[f"{name}_filt_man"] = p_raw, p_f, p_fm
        lt = L["t"]
        act = L["act"]
        smooth = signal.filtfilt(*signal.butter(2, 10.0, fs=400.0), act, axis=0)
        noise = float(np.sqrt(np.mean((act - smooth)[(lt > 0.5) & (lt < 6.0)] ** 2)))
        dn = float(np.std(L["D"][(lt > 0.5) & (lt < 2.0), 0]))
        ph = chain_phase(lpf, F_ROT if notch else None, WC / (2 * math.pi))
        g = dict(ctl.GAINS, kp=RD2["ATC_RAT_RLL_P"] * 3.572, ki=RD2["ATC_RAT_RLL_I"] * 3.572,
                 kd=RD2["ATC_RAT_RLL_D"] * 3.572, gyro_hz=lpf)
        L_, *_ = ctl.rate_loop(g)
        notch_cost = ph - chain_phase(lpf, None, WC / (2 * math.pi))
        # the notch hardly changes the gain at crossover, so it takes its phase off the margin
        pm = ctl.margins(L_, ctl.loop_delay())["pm"] + notch_cost
        vib_band = (f > 60) & (f < 200)
        res = dict(gyro_rms_raw=float(np.degrees(np.std(raw[hov, 0]))),
                   gyro_rms_filt=float(np.degrees(np.std(filt[hov, 0] - np.mean(filt[hov, 0])))),
                   gyro_vib_filt=float(np.degrees(math.sqrt(np.trapezoid(p_f[vib_band], f[vib_band])))),
                   gyro_vib_filt_man=float(np.degrees(math.sqrt(np.trapezoid(p_fm[vib_band],
                                                                               f[vib_band])))),
                   motor_noise=noise, d_noise=dn, phase_at_wc=ph, notch_phase_cost=notch_cost,
                   pm=pm, pos_final=float(log["p"][-1, 0]))
        out[name] = res
        arr[f"{name}_act_t"], arr[f"{name}_act"] = lt, act[:, 0]
        print(f"{name:8s}: gyro rms raw {res['gyro_rms_raw']:.2f} deg/s, filtered "
              f"{res['gyro_rms_filt']:.3f}; vibration left {res['gyro_vib_filt']:.3f} (hover) "
              f"{res['gyro_vib_filt_man']:.3f} (manoeuvre); motor noise {noise * 100:.3f} %; "
              f"D std {dn:.4f}; phase at wc {ph:.1f} deg (notch {notch_cost:.1f}); PM {pm:.1f}")
    out["f_rot_hover"] = F_ROT
    fcl.save("filters", out, **arr)


if __name__ == "__main__":
    main()

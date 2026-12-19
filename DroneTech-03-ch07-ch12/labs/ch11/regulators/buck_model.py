"""A buck converter in Python: switched, averaged and loss models (Section 11.4, Lab 11.1).

The switched model integrates the two circuits a buck alternates between, switch on and
switch off, exactly: each is linear, so over a time step x(t+h) = Phi x(t) + Gamma (matrix
exponential). The state x = [inductor current, capacitor voltage]. The diode is linearised
about the load current (V = V0 + Rd i). Discontinuous mode (inductor current reaching
zero) is handled by holding the current at zero until the switch turns on again.

Default values: an LM2596-class module, as in spice/buck.cir.

    b = Buck(vin=12, rload=2.5)
    b.set_duty_for(5.0)         # the duty the LM2596's control loop would settle at
    w = b.steady_waveforms()    # one period at steady state, for plots
    b.losses()                  # loss breakdown and efficiency
"""
from dataclasses import dataclass, field

import numpy as np
from scipy.linalg import expm

VT = 0.02585                    # thermal voltage at 27 degC


@dataclass
class Buck:
    vin: float = 12.0
    fsw: float = 150e3
    L: float = 33e-6
    rdcr: float = 0.05          # inductor winding resistance
    cout: float = 220e-6
    esr: float = 0.15           # output capacitor ESR
    rload: float = 2.5
    vsat0: float = 0.75         # switch drop = vsat0 + rsw * i (LM2596's Darlington)
    rsw: float = 0.14
    d_is: float = 3e-5          # Schottky diode, as in buck.cir
    d_n: float = 1.05
    d_rs: float = 0.03
    t_sw: float = 100e-9        # rise + fall time of the switch (switching loss)
    iq: float = 5e-3            # controller's own supply current
    p_extra: float = 0.0        # other losses (core, gate drive), W, an estimate
    duty: float = 0.5
    _cache: dict = field(default_factory=dict, repr=False)

    # ---- the diode --------------------------------------------------------------------
    def vf(self, i):
        return self.d_n * VT * np.log1p(np.maximum(i, 0) / self.d_is) + self.d_rs * i

    def diode_lin(self, i0):
        """Tangent of the diode curve at current i0: V = V0 + Rd i."""
        rd = self.d_n * VT / (i0 + self.d_is) + self.d_rs
        return self.vf(i0) - rd * i0, rd

    # ---- averaged model ---------------------------------------------------------------
    def io(self, vout):
        return vout / self.rload

    def set_duty_for(self, vout):
        """Duty that gives vout in continuous mode (what a control loop would settle at)."""
        io = self.io(vout)
        vdf = self.vf(io)
        self.duty = ((vout + self.rdcr * io + vdf)
                     / (self.vin - self.vsat0 - self.rsw * io + vdf))
        self._cache.clear()
        return self.duty

    def ripple_pp(self, vout):
        """Inductor current ripple, peak to peak (continuous mode)."""
        return (vout + self.vf(self.io(vout))) * (1 - self.duty) / (self.L * self.fsw)

    # ---- switched model ---------------------------------------------------------------
    def _matrices(self, state, h, i0):
        """Phi, Gamma for 'on', 'off' (diode) or 'idle' over a step h."""
        key = (state, h, round(i0, 3))
        if key in self._cache:
            return self._cache[key]
        R, C, esr = self.rload, self.cout, self.esr
        k = R / (R + esr)                      # vout = k (vc + esr iL)
        if state == "on":
            r_ser, v_src = self.rsw + self.rdcr, self.vin - self.vsat0
        else:
            v0, rd = self.diode_lin(i0)
            r_ser, v_src = rd + self.rdcr, -v0
        A = np.array([[-(r_ser + k * esr) / self.L, -k / self.L],
                      [k / C, -1 / ((R + esr) * C)]])
        b = np.array([v_src / self.L, 0.0])
        if state == "idle":
            A = np.array([[0.0, 0.0], [0.0, -1 / ((R + esr) * C)]])
            b = np.zeros(2)
        M = np.zeros((3, 3))
        M[:2, :2], M[:2, 2] = A, b
        E = expm(M * h)
        self._cache[key] = (E[:2, :2], E[:2, 2])
        return self._cache[key]

    def vout_of(self, x):
        R, esr = self.rload, self.esr
        return R / (R + esr) * (x[1] + esr * x[0])

    def simulate(self, periods, n=200, x0=(0.0, 0.0), record=True):
        """Run `periods` switching periods with n steps each. Returns t, iL, vout, x_end."""
        T = 1 / self.fsw
        n_on = max(1, int(round(self.duty * n)))
        h_on, h_off = self.duty * T / n_on, (1 - self.duty) * T / (n - n_on)
        i0 = max(self.io(5.0), 0.05)
        x = np.array(x0, float)
        ts, il, vo = [], [], []
        t = 0.0
        for _ in range(periods):
            for k in range(n):
                on = k < n_on
                h = h_on if on else h_off
                state = "on" if on else ("off" if x[0] > 0 else "idle")
                P, G = self._matrices(state, h, i0)
                x = P @ x + G
                if not on and x[0] < 0:        # diode stops conducting: discontinuous mode
                    x[0] = 0.0
                t += h
                if record:
                    ts.append(t)
                    il.append(x[0])
                    vo.append(self.vout_of(x))
        return np.array(ts), np.array(il), np.array(vo), x

    def steady_waveforms(self, settle_periods=4000, n=400):
        _, _, _, x = self.simulate(settle_periods, n=40, record=False)
        t, il, vo, _ = self.simulate(1, n=n, x0=x)
        return dict(t=t, il=il, vout=vo, sw_on=(np.arange(n) < round(self.duty * n)))

    # ---- losses -----------------------------------------------------------------------
    def losses(self, vout=5.0):
        io = self.io(vout)
        d = self.duty
        dI = self.ripple_pp(vout)
        i_rms2 = io ** 2 + dI ** 2 / 12                  # inductor current, squared rms
        loss = {
            "switch, conduction": d * (self.vsat0 * io + self.rsw * i_rms2),
            "diode, conduction": (1 - d) * (self.vf(io) * io),
            "inductor winding": self.rdcr * i_rms2,
            "switching edges": 0.5 * self.vin * io * self.t_sw * self.fsw,
            "capacitor ESR": self.esr * dI ** 2 / 12,
            "controller": self.vin * self.iq,
        }
        if self.p_extra:
            loss["core, gate drive (est.)"] = self.p_extra
        p_out = vout * io
        return loss, p_out, p_out / (p_out + sum(loss.values()))


if __name__ == "__main__":
    for vin in (12.0, 16.8):
        b = Buck(vin=vin)
        d = b.set_duty_for(5.0)
        w = b.steady_waveforms()
        loss, pout, eta = b.losses()
        print(f"Vin {vin}: duty {d:.4f}, ripple {b.ripple_pp(5.0):.3f} A p-p, vout "
              f"{w['vout'].mean():.3f} V, ripple {np.ptp(w['vout'])*1e3:.0f} mV, eff {eta*100:.1f} %")
        for k, v in loss.items():
            print(f"   {k:20s} {v:.3f} W")

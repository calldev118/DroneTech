"""A PID controller the way flight controllers write it (book Section 23.2).

Modelled on ArduPilot's AC_PID (libraries/AC_PID/AC_PID.cpp, update_all):
  * the target is low-pass filtered (FLTT) and so is the error (FLTE)
  * the derivative is taken of the filtered error and low-passed again (FLTD);
    d_on='measurement' instead differentiates the measured value (PX4 and Betaflight do this)
  * the integrator only grows while the mixer is not saturated in that direction (`limit`),
    and is clamped to +-IMAX
  * FF adds kff * target (rate feed-forward); the caller adds it to the output
  * SMAX, the slew-rate limiter, lowers P and D while the P+D output keeps changing faster than
    SMAX per second in both directions, i.e. while it oscillates (port of Filter/SlewLimiter.cpp)
Outputs are in the units the gains imply: for RD-2's rate loops, ArduPilot's normalised roll,
pitch and yaw outputs (labs/ch23/rd2fc/params.py gives the N m they mean).
"""
import math


class SlewLimiter:
    """Filter/SlewLimiter.cpp: returns a gain multiplier (0.07..1) for P and D."""
    WINDOW = 0.3          # s, half cycle of the slowest oscillation expected
    GAIN = 1.5
    N_EVENTS = 2

    def __init__(self, smax, tau=1.0):
        self.smax, self.tau = smax, tau
        self.t = 0.0
        self.last = 0.0
        self.rate_f = 0.0
        self.max_pos = self.max_neg = 0.0
        self.t_pos = self.t_neg = 0.0
        self.mod_rate = 0.0
        self.pos_ev = [0.0] * self.N_EVENTS
        self.neg_ev = [0.0] * self.N_EVENTS
        self.i_pos = self.i_neg = 0
        self.pos_stored = self.neg_stored = False

    def modifier(self, sample, dt):
        self.t += dt
        rate = (sample - self.last) / dt
        self.last = sample
        self.rate_f += alpha(dt, 25.0) * (rate - self.rate_f)
        r = self.rate_f
        decay = min(dt, self.tau) / self.tau
        attack = min(2 * decay, 1.0)
        if r > self.max_pos:
            self.max_pos, self.t_pos = r, self.t
        elif self.t - self.t_pos > self.WINDOW:
            self.max_pos *= 1 - decay
        if -r > self.max_neg:
            self.max_neg, self.t_neg = -r, self.t
        elif self.t - self.t_neg > self.WINDOW:
            self.max_neg *= 1 - decay
        if self.smax <= 0:
            return 1.0
        lim_raw = 0.5 * (min(self.max_pos, 10 * self.smax) + min(self.max_neg, 10 * self.smax))
        if not self.pos_stored and r > self.smax:
            self.i_pos %= self.N_EVENTS
            self.pos_ev[self.i_pos] = self.t
            self.i_pos += 1
            self.pos_stored, self.neg_stored = True, False
        if not self.neg_stored and -r > self.smax:
            self.i_neg %= self.N_EVENTS
            self.neg_ev[self.i_neg] = self.t
            self.i_neg += 1
            self.neg_stored, self.pos_stored = True, False
        oldest = min(self.pos_ev + self.neg_ev + [self.t])
        inp = lim_raw
        if self.t - oldest > (self.N_EVENTS + 1) * self.WINDOW:
            inp *= math.exp(-(self.t - oldest - (self.N_EVENTS + 1) * self.WINDOW) / self.tau)
        self.mod_rate = (1 - attack) * self.mod_rate + attack * inp
        self.mod_rate = min(self.mod_rate, inp)
        if self.mod_rate > self.smax:
            return self.smax / (self.smax + self.GAIN * (self.mod_rate - self.smax))
        return 1.0


def alpha(dt, f_hz):
    """First-order low-pass factor; f_hz = 0 means no filter (alpha 1)."""
    if f_hz <= 0:
        return 1.0
    rc = 1.0 / (2 * math.pi * f_hz)
    return dt / (dt + rc)


class PID:
    def __init__(self, kp, ki, kd, imax, fltt=0.0, flte=0.0, fltd=0.0, kff=0.0, smax=0.0,
                 d_on="error"):
        self.kp, self.ki, self.kd, self.imax, self.kff = kp, ki, kd, imax, kff
        self.fltt, self.flte, self.fltd, self.smax = fltt, flte, fltd, smax
        self.d_on = d_on
        self.reset()

    def reset(self):
        self.target = self.error = self.deriv = self.integ = 0.0
        self.meas = 0.0
        self.first = True
        self.p = self.d = 0.0
        self.slew = SlewLimiter(self.smax)
        self.pd_prev = 0.0
        self.dmod = 1.0

    def update(self, target, meas, dt, limit=False):
        """One step. Returns P + I + D (without FF; call ff() for that)."""
        if self.first:
            self.target, self.error, self.deriv, self.meas = target, target - meas, 0.0, meas
            self.first = False
        else:
            err_last, meas_last = self.error, self.meas
            self.target += alpha(dt, self.fltt) * (target - self.target)
            self.error += alpha(dt, self.flte) * ((self.target - meas) - self.error)
            if self.d_on == "error":
                d_raw = (self.error - err_last) / dt
            else:                                  # derivative of the measurement, sign flipped
                d_raw = -(meas - meas_last) / dt
            self.meas = meas
            self.deriv += alpha(dt, self.fltd) * (d_raw - self.deriv)
        # integrator: may only shrink while the output is saturated in that direction
        if self.ki > 0:
            if not limit or (self.integ > 0 > self.error) or (self.integ < 0 < self.error):
                self.integ += self.error * self.ki * dt
                self.integ = max(-self.imax, min(self.imax, self.integ))
        else:
            self.integ = 0.0
        p, d = self.kp * self.error, self.kd * self.deriv
        if self.smax > 0:                          # slew limiter on last cycle's P + D
            self.dmod = self.slew.modifier(self.pd_prev, dt)
            p, d = p * self.dmod, d * self.dmod
        self.pd_prev = p + d
        self.p, self.d = p, d
        return p + self.integ + d

    def ff(self):
        return self.kff * self.target

    def relax(self, dt, tc=0.5):
        """Let the integrator decay towards zero (ArduPilot does this while landed)."""
        self.integ -= self.integ * min(1.0, dt / tc)

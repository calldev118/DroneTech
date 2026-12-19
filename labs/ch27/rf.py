"""Chapter 27: the RF formulas every lab in this folder uses.

All powers in dBm, gains and losses in dB, distances in metres, frequencies in Hz.
Each function names the section of the chapter that derives it.
"""
import math

import numpy as np

C = 299_792_458.0          # speed of light, m/s
K_BOLTZ = 1.380649e-23     # J/K
T0 = 290.0                 # reference temperature for noise, K
R_EARTH = 6_371_000.0      # mean Earth radius, m
K_FACTOR = 4.0 / 3.0       # standard refraction: radio "sees" a larger Earth


# 27.1 decibels -----------------------------------------------------------------------------
def dbm_to_w(dbm):
    return 10 ** ((np.asarray(dbm) - 30.0) / 10.0)


def w_to_dbm(w):
    return 10.0 * np.log10(np.asarray(w)) + 30.0


def wavelength(f):
    return C / f


# 27.2 path loss --------------------------------------------------------------------------
def fspl_db(d, f):
    """Free-space path loss between isotropic antennas: 20 log10(4 pi d / lambda)."""
    return 20.0 * np.log10(4.0 * math.pi * np.asarray(d, float) / wavelength(f))


def fresnel_radius(d1, d2, f, n=1):
    """Radius of the n-th Fresnel zone at a point d1 from one end and d2 from the other."""
    lam = wavelength(f)
    d1 = np.asarray(d1, float)
    d2 = np.asarray(d2, float)
    return np.sqrt(n * lam * d1 * d2 / (d1 + d2))


def earth_bulge(d1, d2, k=K_FACTOR):
    """Height of the Earth's curve above the chord at a point on the path."""
    return np.asarray(d1, float) * np.asarray(d2, float) / (2.0 * k * R_EARTH)


def radio_horizon(h1, h2, k=K_FACTOR):
    """Longest path (m) over a smooth Earth for antennas at heights h1 and h2 (m)."""
    return math.sqrt(2 * k * R_EARTH * h1) + math.sqrt(2 * k * R_EARTH * h2)


def two_ray_loss_db(d, f, h1, h2, gamma=-1.0):
    """Path loss with the direct ray and one ray reflected from flat ground.

    gamma is the ground's reflection coefficient (-1: grazing, horizontal polarisation,
    or a good conductor). Returns loss in dB (positive), including the free-space part.
    """
    d = np.asarray(d, float)
    lam = wavelength(f)
    r_dir = np.sqrt(d ** 2 + (h2 - h1) ** 2)
    r_ref = np.sqrt(d ** 2 + (h2 + h1) ** 2)
    k = 2 * math.pi / lam
    field = np.exp(-1j * k * r_dir) / r_dir + gamma * np.exp(-1j * k * r_ref) / r_ref
    return -20.0 * np.log10(np.abs(field) * lam / (4 * math.pi))


def gamma_ground(theta_graz, f, eps_r=15.0, sigma=0.005, pol="V"):
    """Fresnel reflection coefficient of flat ground at a grazing angle (rad).

    eps_r and sigma (S/m) for 'average ground' are ASSUMED textbook values.
    """
    eps = eps_r - 1j * sigma / (2 * math.pi * f * 8.854e-12)
    s = np.sin(theta_graz)
    root = np.sqrt(eps - np.cos(theta_graz) ** 2)
    if pol == "H":
        return (s - root) / (s + root)
    return (eps * s - root) / (eps * s + root)


def two_ray_ground_db(d, f, h1, h2, eps_r=15.0, sigma=0.005, pol="V"):
    """Two-ray loss with the real ground's reflection coefficient at each distance."""
    d = np.asarray(d, float)
    lam = wavelength(f)
    k = 2 * math.pi / lam
    r_dir = np.sqrt(d ** 2 + (h2 - h1) ** 2)
    r_ref = np.sqrt(d ** 2 + (h2 + h1) ** 2)
    g = gamma_ground(np.arctan2(h1 + h2, d), f, eps_r, sigma, pol)
    field = np.exp(-1j * k * r_dir) / r_dir + g * np.exp(-1j * k * r_ref) / r_ref
    return -20.0 * np.log10(np.abs(field) * lam / (4 * math.pi))


def knife_edge_db(v):
    """Diffraction loss over one knife edge (ITU-R P.526 approximation), v > -0.78."""
    v = np.asarray(v, float)
    out = np.zeros_like(v)
    m = v > -0.78
    out[m] = 6.9 + 20 * np.log10(np.sqrt((v[m] - 0.1) ** 2 + 1) + v[m] - 0.1)
    return out


def fresnel_v(h, d1, d2, f):
    """Fresnel-Kirchhoff parameter for an edge h metres above the line of sight."""
    lam = wavelength(f)
    return h * np.sqrt(2.0 * (d1 + d2) / (lam * d1 * d2))


# 27.3 noise and sensitivity --------------------------------------------------------------
def noise_floor_dbm(bw_hz, nf_db=0.0):
    """kTB at 290 K plus the receiver's noise figure."""
    return 10 * math.log10(K_BOLTZ * T0 * 1000.0) + 10 * math.log10(bw_hz) + nf_db


def sensitivity_dbm(bw_hz, nf_db, snr_db):
    return noise_floor_dbm(bw_hz, nf_db) + snr_db


def range_for_loss(loss_db, f):
    """Distance at which free-space loss equals loss_db."""
    return wavelength(f) / (4 * math.pi) * 10 ** (loss_db / 20.0)


# 27.4 antennas ---------------------------------------------------------------------------
def dipole_gain_dbi(theta):
    """Half-wave dipole gain (dBi) at angle theta (rad) from its axis."""
    theta = np.asarray(theta, float)
    s = np.sin(theta)
    s = np.where(np.abs(s) < 1e-9, 1e-9, s)
    f = np.cos(math.pi / 2 * np.cos(theta)) / s
    return 10 * np.log10(np.maximum(f ** 2, 1e-30) * 1.6409)


def plf(ar1, ar2, dtau):
    """Polarisation loss factor between two antennas (0..1).

    ar1, ar2: signed axial ratios (+ right-hand, - left-hand, inf linear), dtau: angle
    between their major axes (rad). The standard formula for two elliptical waves.
    """
    def term(ar):
        return (1, 0) if math.isinf(ar) else (ar, 1)
    # write AR = a/b and multiply through so linear (b = 0) needs no limit
    a1, b1 = term(ar1)
    a2, b2 = term(ar2)
    num = 4 * a1 * b1 * a2 * b2 + (a1 ** 2 - b1 ** 2) * (a2 ** 2 - b2 ** 2) * math.cos(2 * dtau)
    den = 2 * (a1 ** 2 + b1 ** 2) * (a2 ** 2 + b2 ** 2)
    return 0.5 + num / den


# Link budget -----------------------------------------------------------------------------
def link_budget(tx_dbm, g_tx, g_rx, losses, f, d, sens_dbm):
    """Return (received dBm, margin dB, rows) for free space at distance d.

    losses: list of (name, dB) other than path loss, positive numbers.
    """
    pl = float(fspl_db(d, f))
    rows = [("Transmitter power", tx_dbm), ("Transmit antenna gain", g_tx)]
    rows += [(n, -v) for n, v in losses if n.startswith("TX")]
    rows += [(f"Free-space loss at {d / 1000:g} km", -pl), ("Receive antenna gain", g_rx)]
    rows += [(n, -v) for n, v in losses if not n.startswith("TX")]
    prx = sum(v for _, v in rows)
    return prx, prx - sens_dbm, rows

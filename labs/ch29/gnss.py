"""A small GNSS toolkit for Chapter 29, written to be read, and checked against pyproj,
RTKLIB 2.4.3 and the IGS precise orbits by check_tools.py.

WGS84 frames, RINEX 3 readers (only what the labs need), broadcast orbits for GPS,
Galileo and NavIC (the same Kepler model, IS-GPS-200 Table 20-IV), the Klobuchar and
Saastamoinen delay models, single-point positioning by least squares, and DOP.
"""
from pathlib import Path

import numpy as np

C = 299792458.0                   # speed of light, m/s
OMGE = 7.2921151467e-5            # Earth rotation rate (IS-GPS-200), rad/s
MU = {"G": 3.986005e14, "E": 3.986004418e14, "I": 3.986005e14}   # m^3/s^2
A_WGS = 6378137.0                 # WGS84 semi-major axis, m
F_WGS = 1 / 298.257223563         # WGS84 flattening
E2 = F_WGS * (2 - F_WGS)          # first eccentricity squared
F_REL = -4.442807633e-10          # relativistic clock term, s/m^0.5
F_L1, F_L5 = 1.57542e9, 1.17645e9
CODE = {"G": "C1C", "E": "C1C", "I": "C5A"}      # the signal each system uses here


# ---------------------------------------------------------------- frames
def geodetic_to_ecef(lat, lon, h):
    """Latitude, longitude (radians) and ellipsoidal height (m) to ECEF x, y, z (m)."""
    n = A_WGS / np.sqrt(1 - E2 * np.sin(lat) ** 2)        # prime-vertical radius
    return np.array([(n + h) * np.cos(lat) * np.cos(lon),
                     (n + h) * np.cos(lat) * np.sin(lon),
                     (n * (1 - E2) + h) * np.sin(lat)])


def ecef_to_geodetic(xyz):
    """ECEF (m) to latitude, longitude (radians) and height (m), by iteration."""
    x, y, z = xyz
    lon = np.arctan2(y, x)
    p = np.hypot(x, y)
    lat = np.arctan2(z, p * (1 - E2))
    for _ in range(8):                                     # converges in 3 to 4 steps
        n = A_WGS / np.sqrt(1 - E2 * np.sin(lat) ** 2)
        h = p / np.cos(lat) - n
        lat = np.arctan2(z, p * (1 - E2 * n / (n + h)))
    n = A_WGS / np.sqrt(1 - E2 * np.sin(lat) ** 2)
    return lat, lon, p / np.cos(lat) - n


def enu_matrix(lat, lon):
    """Rows: unit vectors east, north, up at (lat, lon), in ECEF."""
    sl, cl, so, co = np.sin(lat), np.cos(lat), np.sin(lon), np.cos(lon)
    return np.array([[-so, co, 0.0],
                     [-sl * co, -sl * so, cl],
                     [cl * co, cl * so, sl]])


def ecef_to_enu(xyz, ref):
    """ECEF points (n x 3 or 3) as east, north, up (m) from the ECEF point ref."""
    lat, lon, _ = ecef_to_geodetic(ref)
    return (np.asarray(xyz) - ref) @ enu_matrix(lat, lon).T


def az_el(rx, sat):
    """Azimuth and elevation (radians) of a satellite seen from receiver rx (ECEF)."""
    e, n, u = ecef_to_enu(sat, rx)
    return np.arctan2(e, n) % (2 * np.pi), np.arctan2(u, np.hypot(e, n))


# ---------------------------------------------------------------- RINEX 3 navigation
def _f(s):
    s = s.strip().replace("D", "E").replace("d", "e")
    return float(s) if s else 0.0


def read_nav(path, systems="GEI"):
    """Broadcast ephemerides from a RINEX 3 navigation file: {prn: [eph, ...]}, each
    eph a dict with the IS-GPS-200 names. Also returns the GPS Klobuchar alpha, beta."""
    lines = Path(path).read_text().splitlines()
    k = next(i for i, l in enumerate(lines) if "END OF HEADER" in l)
    alpha = beta = None
    for l in lines[:k]:
        if l[60:].startswith("IONOSPHERIC CORR"):
            vals = [_f(l[5 + 12 * j:17 + 12 * j]) for j in range(4)]
            if l.startswith("GPSA"):
                alpha = vals
            elif l.startswith("GPSB"):
                beta = vals
    eph, i = {}, k + 1
    while i < len(lines):
        l = lines[i]
        sysc = l[:1]
        nlines = {"R": 3, "S": 3}.get(sysc, 7)          # GLONASS, SBAS: 3 more lines
        if sysc not in systems:
            i += 1 + nlines
            continue
        prn = l[:3]
        y, mo, d, hh, mi, ss = (int(v) for v in l[4:23].split())
        v = [_f(l[23 + 19 * j:42 + 19 * j]) for j in range(3)]
        for j in range(1, 8):
            m = lines[i + j]
            v += [_f(m[4 + 19 * q:23 + 19 * q]) for q in range(4)]
        e = dict(toc_ymdhms=(y, mo, d, hh, mi, ss), af0=v[0], af1=v[1], af2=v[2],
                 iode=v[3], crs=v[4], dn=v[5], m0=v[6], cuc=v[7], e=v[8], cus=v[9],
                 sqrta=v[10], toe=v[11], cic=v[12], omg0=v[13], cis=v[14], i0=v[15],
                 crc=v[16], omg=v[17], omgd=v[18], idot=v[19], week=v[21],
                 health=v[24], tgd=v[25], bgd2=v[26])
        e["toc"] = tow((y, mo, d, hh, mi, ss))
        eph.setdefault(prn, []).append(e)
        i += 1 + nlines
    return eph, alpha, beta


def tow(ymdhms):
    """Seconds into the GPS week of a calendar date/time (GPS time scale)."""
    import datetime as dt
    y, mo, d, hh, mi, ss = ymdhms
    t = dt.datetime(y, mo, d, hh, mi, int(ss)) - dt.datetime(1980, 1, 6)
    return (t.total_seconds() + (ss - int(ss))) % 604800


def select(ephs, t):
    """The healthy ephemeris with toe nearest to t (seconds of week), or None."""
    good = [e for e in ephs if e["health"] == 0]
    if not good:
        return None
    e = min(good, key=lambda e: abs(_dt(t, e["toe"])))
    return e if abs(_dt(t, e["toe"])) < 4 * 3600 else None


def _dt(t, t0):
    """t - t0 with the week crossover handled (IS-GPS-200 20.3.3.4.3)."""
    d = t - t0
    return d - 604800 if d > 302400 else d + 604800 if d < -302400 else d


def sat_pos(e, t, sysc="G"):
    """Satellite ECEF position (m, Earth-fixed at time t) and clock offset (s) from a
    broadcast ephemeris at transmission time t (seconds of week)."""
    a = e["sqrta"] ** 2
    tk = _dt(t, e["toe"])
    n = np.sqrt(MU[sysc] / a ** 3) + e["dn"]                # corrected mean motion
    m = e["m0"] + n * tk                                    # mean anomaly
    ea = m
    for _ in range(30):                                     # Kepler: E = M + e sin E
        ea_new = m + e["e"] * np.sin(ea)
        if abs(ea_new - ea) < 1e-13:
            break
        ea = ea_new
    nu = np.arctan2(np.sqrt(1 - e["e"] ** 2) * np.sin(ea), np.cos(ea) - e["e"])
    phi = nu + e["omg"]                                     # argument of latitude
    s2, c2 = np.sin(2 * phi), np.cos(2 * phi)
    u = phi + e["cus"] * s2 + e["cuc"] * c2
    r = a * (1 - e["e"] * np.cos(ea)) + e["crs"] * s2 + e["crc"] * c2
    i = e["i0"] + e["idot"] * tk + e["cis"] * s2 + e["cic"] * c2
    xp, yp = r * np.cos(u), r * np.sin(u)                   # in the orbital plane
    om = e["omg0"] + (e["omgd"] - OMGE) * tk - OMGE * e["toe"]
    pos = np.array([xp * np.cos(om) - yp * np.cos(i) * np.sin(om),
                    xp * np.sin(om) + yp * np.cos(i) * np.cos(om),
                    yp * np.sin(i)])
    dtc = _dt(t, e["toc"])
    clk = e["af0"] + e["af1"] * dtc + e["af2"] * dtc ** 2 \
        + F_REL * e["e"] * e["sqrta"] * np.sin(ea)          # relativistic term
    return pos, clk


# ---------------------------------------------------------------- RINEX 3 observations
def read_obs(path, every=30, systems="GEI"):
    """Pseudoranges from a RINEX 3 observation file, one epoch every `every` seconds:
    list of (seconds of week, {prn: (pseudorange m, C/N0 dB-Hz)})."""
    types, out, take = {}, [], False
    with open(path) as f:
        for l in f:
            if "SYS / # / OBS TYPES" in l:
                if l[0] != " ":
                    cur = l[0]
                    types[cur] = l[7:60].split()
                else:
                    types[cur] += l[7:60].split()
            if "END OF HEADER" in l:
                break
        idx = {s: (types[s].index(CODE[s]), types[s].index("S" + CODE[s][1:]))
               for s in systems if s in types and CODE[s] in types[s]}
        for l in f:
            if l[0] == ">":
                y, mo, d, hh, mi = (int(v) for v in l[2:18].split())
                ss = float(l[18:29])
                t = tow((y, mo, d, hh, mi, ss))
                take = round(t) % every == 0 and int(l[31]) == 0
                if take:
                    out.append((t, {}))
                continue
            if not take or l[0] not in idx:
                continue
            ic, isn = idx[l[0]]
            pr = l[3 + 16 * ic:17 + 16 * ic].strip()
            sn = l[3 + 16 * isn:17 + 16 * isn].strip()
            if pr:
                out[-1][1][l[:3]] = (float(pr), float(sn) if sn else 0.0)
    return out


def rinex_approx(path):
    for l in open(path):
        if "APPROX POSITION XYZ" in l:
            return np.array([float(v) for v in l[:42].split()])


# ---------------------------------------------------------------- delays
def klobuchar(t, lat, lon, az, el, alpha, beta, freq=F_L1):
    """Ionospheric delay (m) on `freq` from the GPS broadcast model (IS-GPS-200
    20.3.3.5.2.5), in semicircles as the ICD writes it."""
    lat_s, lon_s = lat / np.pi, lon / np.pi
    el_s = el / np.pi
    psi = 0.0137 / (el_s + 0.11) - 0.022                    # Earth-centred angle
    phi_i = np.clip(lat_s + psi * np.cos(az), -0.416, 0.416)
    lam_i = lon_s + psi * np.sin(az) / np.cos(phi_i * np.pi)
    phi_m = phi_i + 0.064 * np.cos((lam_i - 1.617) * np.pi)  # geomagnetic latitude
    tl = (43200 * lam_i + t) % 86400                        # local time at the IPP
    f = 1 + 16 * (0.53 - el_s) ** 3                         # obliquity factor
    amp = max(sum(a * phi_m ** n for n, a in enumerate(alpha)), 0.0)
    per = max(sum(b * phi_m ** n for n, b in enumerate(beta)), 72000.0)
    x = 2 * np.pi * (tl - 50400) / per
    d = f * (5e-9 + amp * (1 - x * x / 2 + x ** 4 / 24)) if abs(x) < 1.57 else f * 5e-9
    return C * d * (F_L1 / freq) ** 2


def saastamoinen(lat, h, el, humidity=0.7):
    """Tropospheric delay (m) with a standard atmosphere, the model RTKLIB uses."""
    if el <= 0 or h < -100 or h > 1e4:
        return 0.0
    hgt = max(h, 0.0)
    pres = 1013.25 * (1 - 2.2557e-5 * hgt) ** 5.2568
    temp = 15.0 - 6.5e-3 * hgt + 273.16
    e = 6.108 * humidity * np.exp((17.15 * temp - 4684.0) / (temp - 38.45))
    z = np.pi / 2 - el
    dry = 0.0022768 * pres / (1 - 0.00266 * np.cos(2 * lat) - 0.00028 * hgt / 1e3)
    wet = 0.002277 * (1255.0 / temp + 0.05) * e
    return (dry + wet) / np.cos(z)


# ---------------------------------------------------------------- positioning
def spp(t, obs, nav, alpha, beta, x0=None, mask=np.radians(10), iono=True, tropo=True,
        systems="G", max_gdop=30.0, sagnac=True):
    """Single-point position from one epoch of pseudoranges by iterated least squares.
    Unknowns: x, y, z and one receiver clock offset per system (in metres).
    Returns dict(xyz, clock, used, dop, residuals), or None when there are too few
    satellites or the geometry is too poor (GDOP above max_gdop, as RTKLIB)."""
    sats = sorted(p for p in obs if p[0] in systems and p in nav)
    syss = sorted({p[0] for p in sats})
    x = np.zeros(3 + len(syss)) if x0 is None else np.r_[x0, np.zeros(len(syss))]
    for it in range(10):
        rows, res, used, wts = [], [], [], []
        lat, lon, h = ecef_to_geodetic(x[:3]) if np.linalg.norm(x[:3]) > 1e6 else (0, 0, 0)
        for p in sats:
            pr, cn0 = obs[p]
            e = select(nav[p], t)
            if e is None:
                continue
            tx = t - pr / C                                  # transmission time, first guess
            _, clk = sat_pos(e, tx, p[0])
            tx -= clk
            pos, clk = sat_pos(e, tx, p[0])
            tau = np.linalg.norm(pos - x[:3]) / C if it else pr / C
            ang = OMGE * tau if sagnac else 0.0             # Earth turned during travel
            pos = np.array([pos[0] * np.cos(ang) + pos[1] * np.sin(ang),
                            -pos[0] * np.sin(ang) + pos[1] * np.cos(ang), pos[2]])
            rng = np.linalg.norm(pos - x[:3])
            los = (pos - x[:3]) / rng
            el = np.pi / 2
            corr = 0.0
            if it:
                az, el = az_el(x[:3], pos)
                if el < mask:
                    continue
                if iono:
                    f = F_L5 if p[0] == "I" else F_L1
                    corr += klobuchar(t, lat, lon, az, el, alpha, beta, f)
                if tropo:
                    corr += saastamoinen(lat, h, el)
            # group delay of the signal used: TGD for GPS L1 C/A and NavIC L5; for
            # Galileo E1 the I/NAV BGD(E1, E5b)
            tgd = C * (e["bgd2"] if p[0] == "E" else e["tgd"])
            k = syss.index(p[0])
            pred = rng + x[3 + k] - C * clk + tgd + corr
            g = np.r_[-los, np.eye(len(syss))[k]]
            rows.append(g)
            res.append(pr - pred)
            used.append(p)
            wts.append(np.sin(el) ** 2)                      # low satellites count less
        if len(rows) < 3 + len(syss):
            return None
        gm, r, w = np.array(rows), np.array(res), np.array(wts)
        dx = np.linalg.lstsq(gm * np.sqrt(w)[:, None], r * np.sqrt(w), rcond=None)[0]
        x += dx
        if np.linalg.norm(dx[:3]) < 1e-4:
            break
    lat, lon, _ = ecef_to_geodetic(x[:3])
    d = dop(np.array(rows), lat, lon, len(syss))
    if d["G"] > max_gdop:
        return None
    return dict(xyz=x[:3].copy(), clock=x[3:].copy(), used=used, dop=d,
                residuals=np.array(res))


def dop(g, lat, lon, nclk=1):
    """GDOP, PDOP, HDOP, VDOP, TDOP from the geometry matrix rows [-los, clocks]."""
    r = enu_matrix(lat, lon)
    ge = np.c_[g[:, :3] @ r.T, g[:, 3:]]                     # line of sight in E, N, U
    q = np.linalg.inv(ge.T @ ge)
    return dict(G=float(np.sqrt(np.trace(q))), P=float(np.sqrt(q[0, 0] + q[1, 1] + q[2, 2])),
                H=float(np.sqrt(q[0, 0] + q[1, 1])), V=float(np.sqrt(q[2, 2])),
                T=float(np.sqrt(q[3, 3])))


def read_pos(path):
    """RTKLIB .pos in xyz format: arrays of seconds of day, xyz, Q flag, satellites."""
    t, xyz, q, ns = [], [], [], []
    for l in Path(path).read_text().splitlines():
        if not l or l[0] == "%":
            continue
        v = l.split()
        hh, mm, ss = v[1].split(":")
        t.append(int(hh) * 3600 + int(mm) * 60 + float(ss))
        xyz.append([float(a) for a in v[2:5]])
        q.append(int(v[5]))
        ns.append(int(v[6]))
    return np.array(t), np.array(xyz), np.array(q), np.array(ns)

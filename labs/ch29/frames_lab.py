"""Lab 29.1: WGS84, ECEF, ENU, UTM and the geoid, checked against pyproj (PROJ).

    tools/venv/bin/python labs/ch29/frames_lab.py          # a few seconds

Needs labs/ch29/data/us_nga_egm96_15.tif (fetch_data.py). Writes results/frames.json.
"""
import json
from pathlib import Path

import numpy as np
import pyproj

import gnss

HERE = Path(__file__).resolve().parent
DATA, RES = HERE / "data", HERE / "results"
pyproj.datadir.append_data_dir(str(DATA))               # the EGM96 grid lives here

# RD-2's home in the earlier labs (New Delhi), Bangalore's IGS station (24 h PPP
# position, Lab 29.3) and the Seychelles rover station
SITES = {"RD-2 home, New Delhi": (28.6129, 77.2295, None, 216.0),   # height above MSL
         "IISC, Bangalore": (13.021173, 77.570384, 843.703, None),  # ellipsoidal
         "SEYG, Seychelles": (-4.67873, 55.530634, -37.596, None)}
LATLON_TO_M = 0.011131884502145034          # ArduPilot: metres per 1e-7 degree


def ardupilot_distance(lat1, lon1, lat2, lon2):
    """ArduPilot's Location::get_distance(): a sphere of radius 6,378,100 m, with the
    longitude scaled by the cosine of the mean latitude."""
    dlat = (lat2 - lat1) * 1e7
    dlon = (lon2 - lon1) * 1e7 * np.cos(np.radians((lat1 + lat2) / 2))
    return np.hypot(dlat, dlon) * LATLON_TO_M


def main():
    RES.mkdir(exist_ok=True)
    to_ecef = pyproj.Transformer.from_crs(4979, 4978, always_xy=True)
    to_msl = pyproj.Transformer.from_crs(4979, "EPSG:4326+5773", always_xy=True)
    geod = pyproj.Geod(ellps="WGS84")
    out = {"sites": {}}
    worst = 0.0
    for name, (lat, lon, h, msl) in SITES.items():
        # geoid height N: ellipsoidal height h = height above sea level H + N
        _, _, h_test = to_msl.transform(lon, lat, 0.0)
        n_geoid = -h_test                       # height 0 on the ellipsoid is -N above MSL
        if h is None:
            h = msl + n_geoid
        else:
            msl = h - n_geoid
        mine = gnss.geodetic_to_ecef(np.radians(lat), np.radians(lon), h)
        ref = np.array(to_ecef.transform(lon, lat, h))
        back = gnss.ecef_to_geodetic(mine)
        err_back = np.linalg.norm(gnss.geodetic_to_ecef(*back) - mine)
        zone = int((lon + 180) // 6) + 1
        utm = pyproj.Proj(proj="utm", zone=zone, ellps="WGS84",
                          south=lat < 0)
        e_utm, n_utm = utm(lon, lat)
        fac = utm.get_factors(lon, lat)
        worst = max(worst, float(np.linalg.norm(mine - ref)), float(err_back))
        out["sites"][name] = dict(
            lat=lat, lon=lon, h_ellipsoid=round(h, 3), h_msl=round(msl, 3),
            geoid_N=round(n_geoid, 3), ecef=[round(v, 3) for v in mine],
            ecef_minus_pyproj_mm=round(1000 * float(np.linalg.norm(mine - ref)), 6),
            round_trip_mm=round(1000 * float(err_back), 6),
            utm_zone=f"{zone}{'S' if lat < 0 else 'N'}", utm_e=round(e_utm, 3),
            utm_n=round(n_utm, 3), utm_scale=round(fac.meridional_scale, 6),
            grid_convergence_deg=round(fac.meridian_convergence, 4))
        print(f"{name}: N {n_geoid:7.2f} m, h {h:8.2f} m, MSL {msl:7.2f} m, "
              f"UTM {zone}, E {e_utm:,.1f} N {n_utm:,.1f}, scale {fac.meridional_scale:.6f}")

    # a drone 500 m east, 300 m north and 60 m up from home: ENU -> ECEF -> ENU
    lat, lon, _, msl = SITES["RD-2 home, New Delhi"]
    h0 = out["sites"]["RD-2 home, New Delhi"]["h_ellipsoid"]
    home = gnss.geodetic_to_ecef(np.radians(lat), np.radians(lon), h0)
    enu = np.array([500.0, 300.0, 60.0])
    p = home + gnss.enu_matrix(np.radians(lat), np.radians(lon)).T @ enu
    out["enu_round_trip_mm"] = round(1000 * float(np.linalg.norm(
        gnss.ecef_to_enu(p, home) - enu)), 9)
    plat, plon, ph = gnss.ecef_to_geodetic(p)
    out["enu_point"] = dict(lat=round(np.degrees(plat), 7), lon=round(np.degrees(plon), 7),
                            h=round(ph, 3), h_gain_from_curvature=round(ph - h0 - 60, 4))

    # how far is "flat enough"? ArduPilot's sphere against the WGS84 geodesic
    rows = []
    for d in (100, 1000, 10000, 100000):
        for az, name in ((0, "north"), (90, "east")):
            lon2, lat2, _ = geod.fwd(lon, lat, az, d)
            ap = ardupilot_distance(lat, lon, lat2, lon2)
            rows.append(dict(distance=d, direction=name, ardupilot=round(ap, 3),
                             error_m=round(ap - d, 3), error_pct=round(100 * (ap - d) / d, 3)))
            print(f"  {d:>7,} m {name:5s}: ArduPilot {ap:12,.3f} m  error {ap - d:+8.3f} m")
    out["flat_earth"] = rows
    # radii of curvature at New Delhi, which explain the north-south error
    phi = np.radians(lat)
    m_rad = gnss.A_WGS * (1 - gnss.E2) / (1 - gnss.E2 * np.sin(phi) ** 2) ** 1.5
    n_rad = gnss.A_WGS / np.sqrt(1 - gnss.E2 * np.sin(phi) ** 2)
    out["radii_delhi"] = dict(meridian_M=round(m_rad, 1), prime_vertical_N=round(n_rad, 1),
                              ardupilot_R=6378100)
    out["worst_mm"] = round(1000 * worst, 6)
    print(f"own conversions vs pyproj: worst {1000 * worst:.6f} mm; "
          f"M {m_rad:,.0f} m, N {n_rad:,.0f} m at New Delhi")
    (RES / "frames.json").write_text(json.dumps(out, indent=1))


if __name__ == "__main__":
    main()

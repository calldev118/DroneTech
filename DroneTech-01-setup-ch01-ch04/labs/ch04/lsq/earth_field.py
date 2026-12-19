"""Earth's magnetic field at any place, from ArduPilot's own table (Chapter 4).

  python3 earth_field.py 17.385 78.487            # Hyderabad
  python3 earth_field.py --tables ~/ardupilot/libraries/AP_Declination/tables.cpp

ArduPilot stores the International Geomagnetic Reference Field (IGRF) as
three 19 x 37 tables (every 10 degrees of latitude and longitude) in
libraries/AP_Declination/tables.cpp, and interpolates between the four
nearest grid points (bilinear interpolation).  This is a Python copy of
AP_Declination::get_mag_field_ef().
"""
import argparse
import math
import os
import re

import numpy as np

# Chapter 3's ArduPilot clone, or the one in the book's folder (Appendix I)
TABLES = "libraries/AP_Declination/tables.cpp"
BOOK = os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "..", "..")
CANDIDATES = [os.path.expanduser("~/ardupilot/" + TABLES),
              os.path.join(BOOK, "tools", "sitl", "ardupilot", TABLES)]
DEFAULT_TABLES = next((c for c in CANDIDATES if os.path.exists(c)), CANDIDATES[0])


def load_tables(path):
    text = open(path).read()
    tables = {}
    for name in ("declination", "inclination", "intensity"):
        body = re.search(name + r"_table\[LAT_TABLE_SIZE\]\[LON_TABLE_SIZE\]"
                         r"\s*=\s*\{(.*?)\};", text, re.S).group(1)
        nums = [float(v.rstrip("f")) for v in
                re.findall(r"-?\d+\.\d+(?:e-?\d+)?f?", body)]
        tables[name] = np.array(nums).reshape(19, 37)
    return tables


def field(lat, lon, tables, res=10.0):
    """Return intensity (gauss), declination and inclination (degrees)."""
    min_lat = math.floor(lat / res) * res
    min_lon = math.floor(lon / res) * res
    i = int((min_lat + 90) / res)
    j = int((min_lon + 180) / res)
    fx = (lon - min_lon) / res
    fy = (lat - min_lat) / res
    out = []
    for name in ("intensity", "declination", "inclination"):
        t = tables[name]
        lo = t[i, j] + fx * (t[i, j + 1] - t[i, j])            # south edge
        hi = t[i + 1, j] + fx * (t[i + 1, j + 1] - t[i + 1, j])  # north edge
        out.append(lo + fy * (hi - lo))
    return tuple(out)


def field_ned(intensity, decl_deg, incl_deg):
    """Field vector in NED: horizontal part points to magnetic north."""
    d, i = math.radians(decl_deg), math.radians(incl_deg)
    return intensity * np.array([math.cos(i) * math.cos(d),
                                 math.cos(i) * math.sin(d), math.sin(i)])


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("lat", type=float, nargs="?", default=17.385)
    ap.add_argument("lon", type=float, nargs="?", default=78.487)
    ap.add_argument("--tables", default=DEFAULT_TABLES)
    a = ap.parse_args()
    if not os.path.exists(a.tables):
        raise SystemExit(f"ArduPilot's {TABLES} not found. Install ArduPilot first "
                         "(Chapter 3) or give --tables <path>.")
    t = load_tables(a.tables)
    F, D, I = field(a.lat, a.lon, t)
    print(f"lat {a.lat}, lon {a.lon}: intensity {F * 1000:.0f} mGauss, "
          f"declination {D:.2f} deg, inclination {I:.2f} deg")
    print("field in NED (mGauss):", np.round(field_ned(F, D, I) * 1000, 1))


if __name__ == "__main__":
    main()

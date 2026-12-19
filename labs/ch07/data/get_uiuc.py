"""Download the propeller wind-tunnel data used in Chapter 7.

Source: UIUC Propeller Data Site, J. B. Brandt, R. W. Deters, G. K. Ananda
and M. S. Selig, University of Illinois at Urbana-Champaign,
https://m-selig.ae.illinois.edu/props/propDB.html

Files are small text tables. Geometry files give chord c/R and blade angle
beta (degrees) against radius r/R. Static files give CT and CP against RPM.
Forward-flight files give CT, CP and efficiency eta against advance ratio J
at one RPM. Coefficients use the propeller convention:
    T = CT rho n^2 D^4,   P = CP rho n^3 D^5,   n in revolutions per second.

Run:  python3 data/get_uiuc.py      (from labs/ch07; skips files already here)
"""
import pathlib
import time

import requests

BASE = "https://m-selig.ae.illinois.edu/props/"
FILES = [
    # RD-2's propeller: APC Slow Flyer 10 x 4.7 (volume 1)
    "volume-1/data/apcsf_10x4.7_geom.txt",
    "volume-1/data/apcsf_10x4.7_static_kt0835.txt",
    "volume-1/data/apcsf_10x4.7_kt0836_4014.txt",
    "volume-1/data/apcsf_10x4.7_kt0837_5018.txt",
    "volume-1/data/apcsf_10x4.7_rd0839_6023.txt",
    "volume-1/data/apcsf_10x4.7_rd0841_6512.txt",
    # Same diameter, more pitch: APC Slow Flyer 10 x 7
    "volume-1/data/apcsf_10x7_geom.txt",
    "volume-1/data/apcsf_10x7_static_kt0827.txt",
    "volume-1/data/apcsf_10x7_kt0833_6006.txt",
    # Blade count: Selig DA4022 9 x 6.75 with 2, 3 and 4 blades (volume 2)
    "volume-2/data/da4022_9x6.75_static_0767rd.txt",
    "volume-2/data/da4022_9x6.75_3b_static_0749md.txt",
    "volume-2/data/da4022_9x6.75_4b_static_1086ga.txt",
    # RD-3 cruise propeller candidates: APC Electric (volume 4)
    "volume-4/data/apce_12x6_static_0629od.txt",
    "volume-4/data/apce_12x6_0634od_5993.txt",
    "volume-4/data/apce_12x8_static_0621od.txt",
    "volume-4/data/apce_12x8_0627od_5964.txt",
    "volume-4/data/apce_13x65_static_0537od.txt",
    "volume-4/data/apce_13x65_0543od_5967.txt",
    "volume-4/data/apce_13x8_static_0547od.txt",
    "volume-4/data/apce_13x8_0553od_5964.txt",
    "volume-4/data/apce_13x10_static_0559od.txt",
    "volume-4/data/apce_13x10_0566od_5958.txt",
    # lower-rpm runs reach the higher advance ratios of RD-3's cruise
    "volume-4/data/apce_12x6_0630od_3040.txt",
    "volume-4/data/apce_12x6_0631od_4030.txt",
    "volume-4/data/apce_12x8_0622od_3026.txt",
    "volume-4/data/apce_12x8_0623od_3997.txt",
    "volume-4/data/apce_13x65_2011od_3030.txt",
    "volume-4/data/apce_13x65_0540od_4043.txt",
    "volume-4/data/apce_13x8_0548od_3020.txt",
    "volume-4/data/apce_13x8_0549od_4002.txt",
    "volume-4/data/apce_13x10_0561od_3040.txt",
    "volume-4/data/apce_13x10_0562od_3995.txt",
    "volume-1/data/apcsf_10x7_kt0830_3999.txt",
]
OUT = pathlib.Path(__file__).resolve().parent / "uiuc"
HEADERS = {"User-Agent": "DroneTechStudyBook/0.1 (personal study, non-commercial)"}


def main():
    OUT.mkdir(exist_ok=True)
    for f in FILES:
        dest = OUT / pathlib.Path(f).name
        if dest.exists() and dest.stat().st_size > 0:
            continue
        r = requests.get(BASE + f, headers=HEADERS, timeout=60)
        r.raise_for_status()
        dest.write_text(r.text)
        print("saved", dest.name, len(r.text), "bytes")
        time.sleep(1.0)
    print(len(list(OUT.glob("*.txt"))), "files in", OUT)


if __name__ == "__main__":
    main()

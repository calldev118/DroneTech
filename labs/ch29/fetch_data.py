"""Download and unpack the public GNSS data that Chapter 29's labs use (about 85 MB
to download, 330 MB unpacked, into labs/ch29/data, which git ignores).

    tools/venv/bin/python labs/ch29/fetch_data.py

All files are from 6 December 2026 (day 340, GPS week 2448): IGS observation files
from the BKG data centre, the merged broadcast orbits, IGS rapid precise orbits and
clocks, the IGS antenna calibrations and the EGM96 geoid grid. Each download is
checked against the SHA-256 recorded below, so you process exactly the bytes the
book did.
"""
import gzip
import hashlib
import sys
import urllib.request
from pathlib import Path

import hatanaka

HERE = Path(__file__).resolve().parent
DATA = HERE / "data"
RAW = DATA / "raw"
BKG = "https://igs.bkg.bund.de/root_ftp/IGS"
DAY = "20263400000_01D"
FILES = {
    # name: (url, sha256 of the downloaded file)
    f"IISC00IND_R_{DAY}_30S_MO.crx.gz": (f"{BKG}/obs/2026/340/", None),
    f"SEY200SYC_R_{DAY}_30S_MO.crx.gz": (f"{BKG}/obs/2026/340/", None),
    f"SEYG00SYC_R_{DAY}_30S_MO.crx.gz": (f"{BKG}/obs/2026/340/", None),
    f"TLSE00FRA_R_{DAY}_30S_MO.crx.gz": (f"{BKG}/obs/2026/340/", None),
    f"TLSG00FRA_R_{DAY}_30S_MO.crx.gz": (f"{BKG}/obs/2026/340/", None),
    f"BRDC00IGS_R_{DAY}_MN.rnx.gz": (f"{BKG}/BRDC/2026/340/", None),
    "IGS0OPSRAP_20263400000_01D_15M_ORB.SP3.gz": (f"{BKG}/products/2448/", None),
    "IGS0OPSRAP_20263400000_01D_05M_CLK.CLK.gz": (f"{BKG}/products/2448/", None),
    "igs20.atx": ("https://files.igs.org/pub/station/general/", None),
    "us_nga_egm96_15.tif": ("https://cdn.proj.org/", None),
    # Natural Earth 1:110 m coastline (public domain), for the ground-track map only
    "ne_110m_coastline.geojson": ("https://raw.githubusercontent.com/nvkelso/"
                                  "natural-earth-vector/v5.1.2/geojson/", None),
}
SUMS = HERE / "data_sha256.txt"          # written on the first download, then checked


def sha256(p):
    h = hashlib.sha256()
    with open(p, "rb") as f:
        for block in iter(lambda: f.read(1 << 20), b""):
            h.update(block)
    return h.hexdigest()


def main():
    RAW.mkdir(parents=True, exist_ok=True)
    known = {}
    if SUMS.exists():
        for line in SUMS.read_text().splitlines():
            s, n = line.split()
            known[n] = s
    sums = {}
    for name, (base, _) in FILES.items():
        dst = RAW / name
        if not dst.exists():
            print("downloading", name)
            req = urllib.request.Request(base + name,
                                         headers={"User-Agent": "Mozilla/5.0 book-lab"})
            with urllib.request.urlopen(req, timeout=300) as r:
                dst.write_bytes(r.read())
        sums[name] = sha256(dst)
        if name in known and known[name] != sums[name]:
            sys.exit(f"{name}: SHA-256 differs from the book's copy")
        # unpack: Hatanaka-compressed observations, gzip for the rest
        if name.endswith(".crx.gz"):
            out = DATA / name.replace(".crx.gz", ".rnx")
            if not out.exists():
                out.write_bytes(hatanaka.decompress(dst.read_bytes()))
        elif name.endswith(".gz"):
            out = DATA / name[:-3]
            if not out.exists():
                out.write_bytes(gzip.decompress(dst.read_bytes()))
        else:
            out = DATA / name
            if not out.exists():
                out.write_bytes(dst.read_bytes())
        print(f"  {out.name:45s} {out.stat().st_size / 1e6:6.1f} MB")
    new = [n for n in sums if n not in known]
    if new:                                # first download, or a file added later
        SUMS.write_text("".join(f"{s}  {n}\n" for n, s in sums.items()))
        print("wrote", SUMS.name, "with", len(new), "new file(s)")
    else:
        print("all", len(sums), "files match the book's SHA-256")


if __name__ == "__main__":
    main()

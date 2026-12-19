"""Run RTKLIB 2.4.3's rnx2rtkp (tools/rtklib, unpacked from the Debian package) with an
option set written from a Python dict, and read its solution back."""
import subprocess
from pathlib import Path

import gnss

ROOT = Path(__file__).resolve().parents[2]
EXE = ROOT / "tools/rtklib/usr/bin/rnx2rtkp"
DATA = Path(__file__).resolve().parent / "data"
NAV = DATA / "BRDC00IGS_R_20263400000_01D_MN.rnx"
SP3 = DATA / "IGS0OPSRAP_20263400000_01D_15M_ORB.SP3"
CLK = DATA / "IGS0OPSRAP_20263400000_01D_05M_CLK.CLK"
ATX = DATA / "igs20.atx"
NAVSYS = dict(G=1, R=4, E=8, J=16, C=32, I=64)       # RTKLIB's system bits

BASE = {"pos1-elmask": 15, "pos1-ionoopt": "brdc", "pos1-tropopt": "saas",
        "pos1-sateph": "brdc", "pos1-tidecorr": "off", "pos2-armode": "continuous",
        "pos2-arthres": 3, "pos2-gloarmode": "off", "out-solformat": "xyz",
        "out-outhead": "on", "ant1-anttype": "*", "ant2-anttype": "*",
        "file-satantfile": str(ATX), "file-rcvantfile": str(ATX)}


def obs(station):
    return DATA / f"{station}_R_20263400000_01D_30S_MO.rnx"


def run(out, rover, mode="single", systems="G", freq="l1", base=None, base_xyz=None,
        precise=False, window=None, **opts):
    """Solve `rover` (station name) with rnx2rtkp; return gnss.read_pos() arrays."""
    o = dict(BASE)
    o["pos1-posmode"] = mode
    o["pos1-frequency"] = freq
    o["pos1-navsys"] = sum(NAVSYS[s] for s in systems)
    if base_xyz is not None:
        o.update({"ant2-postype": "xyz", "ant2-pos1": f"{base_xyz[0]:.4f}",
                  "ant2-pos2": f"{base_xyz[1]:.4f}", "ant2-pos3": f"{base_xyz[2]:.4f}"})
    if mode in ("static", "ppp-static"):
        o["out-solstatic"] = "single"
    if mode == "ppp-static":                     # the reference positions
        o.update({"pos1-ionoopt": "dual-freq", "pos1-tropopt": "est-ztd",
                  "pos1-sateph": "precise", "pos1-tidecorr": "on", "pos1-elmask": 10,
                  "pos1-posopt1": "on", "pos1-posopt2": "on", "pos1-posopt3": "on",
                  "pos1-posopt4": "on", "pos2-armode": "off", "ant1-postype": "llh"})
    o.update({k.replace("__", "-"): v for k, v in opts.items()})
    files = [obs(rover)] + ([obs(base)] if base else []) + [NAV]
    if precise or mode == "ppp-static":
        files += [SP3, CLK]
    conf = Path(out).with_suffix(".conf")            # kept beside the solution
    conf.write_text("".join(f"{k:18s} ={v}\n" for k, v in o.items()))
    try:
        span = [] if window is None else ["-ts", "2026/12/06", window[0],
                                          "-te", "2026/12/06", window[1]]
        subprocess.run([str(EXE), "-k", str(conf), "-o", str(out)] + span
                       + [str(p) for p in files],
                       check=True, stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
    except subprocess.CalledProcessError:
        raise RuntimeError(f"rnx2rtkp failed: options in {conf}")
    return gnss.read_pos(out)

"""A small Python driver for Mark Drela's XFOIL.

XFOIL is a program you type commands into. This module writes those commands
to a file, runs XFOIL in the background with graphics switched off, and reads
the results back as Python lists:

    from xfoilrun import polar, cp
    p = polar("NACA 2412", re=274_000, alphas=(-4, 16, 0.5))
    print(p["CL"], p["CD"])

Finding XFOIL: the environment variable XFOIL, then the copy unpacked in this
book's tools/xfoil folder, then `xfoil` on your PATH (on Ubuntu or WSL:
`sudo apt install xfoil`). Debian and Ubuntu build XFOIL with floating-point
traps switched on, which makes it crash with "Floating point exception"; if
nofpe.so (see nofpe.c in this folder) is found it is preloaded to switch the
traps off.
"""
import os
import shutil
import subprocess
import tempfile
from pathlib import Path

HERE = Path(__file__).resolve().parent
ROOT = HERE.parents[2]
AIRFOILS = HERE / "airfoils"


def _find():
    cands = [os.environ.get("XFOIL"), str(ROOT / "tools/xfoil/usr/bin/xfoil"),
             shutil.which("xfoil")]
    exe = next((c for c in cands if c and Path(c).exists()), None)
    if exe is None:
        raise FileNotFoundError("XFOIL not found: install it or set XFOIL=/path/to/xfoil")
    env = dict(os.environ)
    for so in (HERE / "nofpe.so", ROOT / "tools/xfoil/nofpe.so"):
        if so.exists():
            env["LD_PRELOAD"] = str(so)
            break
    return exe, env


def read_dat(path):
    """Read an airfoil file in Selig format (one loop, TE -> upper -> LE -> lower -> TE)
    or Lednicer format (counts line, then upper LE->TE, then lower LE->TE).
    Returns (name, [(x, y), ...]) in Selig order."""
    lines = [ln.strip() for ln in Path(path).read_text().replace("\r", "").splitlines()]
    name = lines[0]
    rows = []
    for ln in lines[1:]:
        parts = ln.split()
        if len(parts) == 2:
            try:
                rows.append((float(parts[0]), float(parts[1])))
            except ValueError:
                pass
    if rows and rows[0][0] > 1.5:                  # Lednicer: first row holds the counts
        nu, nl = int(rows[0][0]), int(rows[0][1])
        up, lo = rows[1:1 + nu], rows[1 + nu:1 + nu + nl]
        rows = up[::-1] + lo[1:]
    return name, rows


def _airfoil_cmds(airfoil, workdir):
    """Commands that load the airfoil: a 'NACA xxxx' name or a .dat file."""
    if airfoil.upper().startswith("NACA"):
        return [airfoil.upper()]
    path = Path(airfoil)
    if not path.exists():
        path = AIRFOILS / (airfoil.lower() + ".dat")
    name, pts = read_dat(path)
    f = Path(workdir) / "foil.dat"
    f.write_text(name + "\n" + "".join(f"{x:.6f} {y:.6f}\n" for x, y in pts))
    return ["LOAD foil.dat", "PANE"]       # PANE: XFOIL repanels the shape smoothly


def _run(cmds, workdir, timeout=300):
    exe, env = _find()
    script = "\n".join(["PLOP", "G F", ""] + cmds + ["", "QUIT", ""])
    r = subprocess.run([exe], input=script, text=True, cwd=workdir, env=env,
                       capture_output=True, timeout=timeout)
    return r.stdout


def _seq(alphas):
    a0, a1, da = alphas
    out, a = [], a0
    while a <= a1 + 1e-9:
        out.append(round(a, 4))
        a += da
    return out


def polar(airfoil, re, alphas=(-4.0, 16.0, 0.5), ncrit=9.0, mach=0.0, iters=200):
    """Viscous polar. Returns a dict of lists: alpha, CL, CD, CDp, CM, xtr_top, xtr_bot.
    Angles that do not converge are simply missing. Each angle is run from 0 deg
    outwards (positive and negative separately), which helps XFOIL converge."""
    with tempfile.TemporaryDirectory() as wd:
        base = _airfoil_cmds(airfoil, wd) + ["OPER", f"VISC {re:.0f}", f"MACH {mach}",
                                             "VPAR", f"N {ncrit}", "", f"ITER {iters}"]
        seq = _seq(alphas)
        pos = [a for a in seq if a >= 0]
        neg = sorted([a for a in seq if a < 0], reverse=True)
        cmds = list(base) + ["PACC", "polar.txt", ""]
        cmds += [f"ALFA {a}" for a in pos]
        cmds += ["INIT"] + [f"ALFA {a}" for a in [0.0] + neg]
        cmds += ["PACC", ""]
        _run(cmds, wd)
        return parse_polar(Path(wd) / "polar.txt")


def parse_polar(path):
    keys = ["alpha", "CL", "CD", "CDp", "CM", "xtr_top", "xtr_bot"]
    rows = {}
    started = False
    for ln in Path(path).read_text().splitlines():
        if ln.strip().startswith("------"):
            started = True
            continue
        if started and ln.strip():
            v = [float(s) for s in ln.split()[:7]]
            rows[v[0]] = v                       # a repeated angle keeps the last result
    out = {k: [] for k in keys}
    for a in sorted(rows):
        for k, val in zip(keys, rows[a]):
            out[k].append(val)
    return out


def cp(airfoil, alpha, re=None, ncrit=9.0):
    """Pressure coefficient around the airfoil at one angle (inviscid if re is None).
    Returns lists x, y, Cp (XFOIL's surface order: TE -> upper -> LE -> lower -> TE)."""
    with tempfile.TemporaryDirectory() as wd:
        cmds = _airfoil_cmds(airfoil, wd) + ["OPER"]
        if re:
            cmds += [f"VISC {re:.0f}", "VPAR", f"N {ncrit}", "", "ITER 200"]
        cmds += [f"ALFA {alpha}", "CPWR cp.txt", "DUMP bl.txt"]
        _run(cmds, wd)
        xs, cps = [], []
        for ln in (Path(wd) / "cp.txt").read_text().splitlines():
            p = ln.split()
            try:
                vals = [float(s) for s in p]
            except ValueError:
                continue
            if len(vals) >= 2:
                xs.append(vals[0])
                cps.append(vals[-1])
        bl = _parse_dump(Path(wd) / "bl.txt")
    return {"x": xs, "Cp": cps, "bl": bl}


def _parse_dump(path):
    """XFOIL's DUMP file: s, x, y, Ue/Vinf, Dstar, Theta, Cf, H ... per surface point."""
    out = {"s": [], "x": [], "y": [], "ue": [], "dstar": [], "theta": [], "cf": [], "H": []}
    if not Path(path).exists():
        return out
    for ln in Path(path).read_text().splitlines():
        if ln.lstrip().startswith("#"):
            continue
        p = ln.split()
        try:
            v = [float(s) for s in p]
        except ValueError:
            continue
        if len(v) >= 8:
            for k, val in zip(out, v[:8]):
                out[k].append(val)
    return out


def coords(airfoil, n=None):
    """Airfoil coordinates (x, y lists) as XFOIL sees them after paneling."""
    with tempfile.TemporaryDirectory() as wd:
        _run(_airfoil_cmds(airfoil, wd) + ["SAVE shape.dat"], wd)
        name, pts = read_dat(Path(wd) / "shape.dat")
    return [p[0] for p in pts], [p[1] for p in pts]


if __name__ == "__main__":
    p = polar("NACA 2412", 274_000, (-2, 14, 1))
    for a, cl, cd in zip(p["alpha"], p["CL"], p["CD"]):
        print(f"alpha {a:5.1f}  CL {cl:6.3f}  CD {cd:7.5f}  L/D {cl / cd:5.1f}")

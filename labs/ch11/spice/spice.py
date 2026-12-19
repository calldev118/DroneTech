"""Run a SPICE netlist with ngspice from Python and read the results.

The .cir files in this folder are plain SPICE: LTspice opens them too (File > Open, files of
type Netlists), runs them with the .tran line inside and plots any node you click on.
For ngspice this helper adds a small .control block that writes the chosen vectors to a
text file, runs ngspice in batch mode and returns the columns as NumPy arrays.

ngspice is found on the PATH, or in tools/ngspice inside the book's folder (unpacked from
the Debian package without root: see labs/ch11/README.md), or where $NGSPICE points.

    from spice import run
    d = run("buck.cir", ["v(sw)", "i(l1)", "v(out)"], params={"VIN": 12})
    d["time"], d["v(out)"] ...
"""
import os
import re
import shutil
import subprocess
import tempfile
from pathlib import Path

import numpy as np

HERE = Path(__file__).resolve().parent
ROOT = HERE.parents[2]


def ngspice_cmd():
    """Return (command, environment) for ngspice."""
    env = dict(os.environ)
    if os.environ.get("NGSPICE"):
        return os.environ["NGSPICE"], env
    local = ROOT / "tools" / "ngspice" / "usr"
    if (local / "bin" / "ngspice").exists():
        lib = str(local / "lib" / "x86_64-linux-gnu")
        env["LD_LIBRARY_PATH"] = lib + os.pathsep + env.get("LD_LIBRARY_PATH", "")
        env["SPICE_SCRIPTS"] = str(local / "share" / "ngspice" / "scripts")
        return str(local / "bin" / "ngspice"), env
    found = shutil.which("ngspice")
    if found:
        return found, env
    raise FileNotFoundError("ngspice not found: install it (see labs/ch11/README.md) or set NGSPICE")


def set_params(text, params):
    """Replace the values in lines '.param NAME=value' (one parameter per line)."""
    for name, value in (params or {}).items():
        pat = re.compile(rf"^(\.param\s+{name}\s*=\s*)(\S+)", re.I | re.M)
        if not pat.search(text):
            raise KeyError(f".param {name} not found in the netlist")
        text = pat.sub(lambda m: m.group(1) + f"{value:.6g}" if isinstance(value, float)
                       else m.group(1) + str(value), text)
    return text


def run(netlist, vectors, params=None, tran=None):
    """Simulate `netlist` (a .cir file in this folder or a path) and return a dict of arrays.

    vectors: names as ngspice prints them, e.g. "v(out)", "i(l1)", "v(g)-v(s)".
    params:  {"NAME": value} replacing '.param NAME=...' lines.
    tran:    optional replacement for the '.tran' line, e.g. ".tran 10n 2m 1.9m".
    """
    path = Path(netlist)
    if not path.is_absolute():
        path = HERE / path
    text = set_params(path.read_text(), params)
    if tran:
        text = re.sub(r"^\.tran.*$", tran, text, flags=re.I | re.M)
    body = re.sub(r"^\.end\s*$", "", text, flags=re.I | re.M)
    cmd, env = ngspice_cmd()
    with tempfile.TemporaryDirectory() as tmp:
        out = Path(tmp) / "out.txt"
        ctl = (".control\nset wr_singlescale\nset wr_vecnames\noption numdgt=8\nrun\n"
               f"wrdata {out} " + " ".join(vectors) + "\nquit\n.endc\n.end\n")
        cir = Path(tmp) / "run.cir"
        cir.write_text(body + ctl)
        res = subprocess.run([cmd, "-b", str(cir)], capture_output=True, text=True, env=env,
                             cwd=tmp, timeout=600)
        if not out.exists():
            raise RuntimeError("ngspice failed:\n" + res.stdout[-2000:] + res.stderr[-2000:])
        names = out.read_text().splitlines()[0].split()
        data = np.loadtxt(out, skiprows=1)
    return {n: data[:, k] for k, n in enumerate(names)}


if __name__ == "__main__":
    cmd, _ = ngspice_cmd()
    print("ngspice:", cmd)
    print(subprocess.run([cmd, "--version"], capture_output=True, text=True,
                         env=ngspice_cmd()[1]).stdout.strip().splitlines()[1])

"""check_setup.py - is this computer ready for the book's labs? (Chapter 3)

Run inside WSL2 Ubuntu:  python3 labs/ch03/setup/check_setup.py
Uses only the Python standard library, so it runs even before you install anything.
"""
import os
import platform
import shutil
import subprocess
import sys
from pathlib import Path

OK, WARN, BAD = "ok  ", "warn", "FAIL"


def line(status, what, detail=""):
    print(f"[{status}] {what:<28} {detail}")


def version(cmd):
    """First line of '<cmd> --version', or None if the program is missing."""
    if not shutil.which(cmd[0]):
        return None
    out = subprocess.run(cmd, capture_output=True, text=True)
    return (out.stdout or out.stderr).strip().splitlines()[0]


def meminfo_gb(key):
    for row in Path("/proc/meminfo").read_text().splitlines():
        if row.startswith(key + ":"):
            return int(row.split()[1]) / 1024 / 1024
    return 0.0


def main():
    kernel = platform.release()
    in_wsl = "microsoft" in kernel.lower()
    line(OK if in_wsl else WARN, "Running in WSL2", kernel if in_wsl else f"no ({kernel}); fine on native Linux")

    ram = meminfo_gb("MemTotal")
    swap = meminfo_gb("SwapTotal")
    line(OK if ram >= 7.5 else WARN, "RAM for Linux", f"{ram:.1f} GB (want 8 GB or more), swap {swap:.1f} GB")
    line(OK if os.cpu_count() >= 4 else WARN, "CPU threads", str(os.cpu_count()))

    free_gb = shutil.disk_usage(Path.home()).free / 1e9
    line(OK if free_gb >= 40 else WARN, "Free disk in home folder", f"{free_gb:.0f} GB (want 40 GB or more)")

    cwd = Path.cwd()
    on_windows_drive = str(cwd).startswith("/mnt/")
    line(BAD if on_windows_drive else OK, "Working folder", f"{cwd}" + ("  <- move to ~/ (Linux disk)" if on_windows_drive else ""))

    py_ok = sys.version_info >= (3, 12)
    line(OK if py_ok else BAD, "Python", platform.python_version())
    in_venv = sys.prefix != sys.base_prefix
    line(OK if in_venv else WARN, "Virtual environment", sys.prefix if in_venv else "not active (source ~/dt-venv/bin/activate)")

    for mod in ("numpy", "matplotlib", "scipy", "pymavlink"):
        try:
            m = __import__(mod)
            line(OK, f"  {mod}", getattr(m, "__version__", "installed"))
        except ImportError:
            line(WARN, f"  {mod}", "missing (pip install " + mod + ")")

    for cmd in (["git", "--version"], ["gcc", "--version"], ["cmake", "--version"], ["ninja", "--version"]):
        v = version(cmd)
        line(OK if v else WARN, cmd[0], v or "missing (sudo apt install ...)")


if __name__ == "__main__":
    main()

"""Count the instructions of one attitude-update step on five cores (Renode).

    python3 labs/ch15/mcus/bench/run_bench.py

Builds quat.c for each core with the GNU Arm toolchain, runs it in Renode on a
bare core with flash and RAM, and reads Renode's executed-instruction counter
after 1000 steps and after 0 steps; the difference / 1000 is one step.
Instructions are not cycles (a soft-float call, a flash wait state or a
divide takes several cycles), but the ratio between cores is the lesson:
without an FPU, every float multiply is a library call of dozens of
instructions. Writes ../../results/fpu_bench.csv.
"""
import os
import re
import shutil
import subprocess
import sys
from pathlib import Path

sys.dont_write_bytecode = True
HERE = Path(__file__).resolve().parent
ROOT = HERE.parents[3]
RES = HERE.parents[1] / "results"
GCC = next((ROOT / "tools" / "arm").glob("*/bin/arm-none-eabi-gcc"))
RENODE_DIR = next((ROOT / "tools" / "renode").glob("renode_*"))
HOME = ROOT / "tools" / "renode" / "home"
BUILD = ROOT / "tools" / "cache" / "fpu_bench"

VARIANTS = [   # name, Renode core, compiler flags, REAL type, example chips
    ("M0+, float (software)", "cortex-m0+", ["-mcpu=cortex-m0plus", "-mfloat-abi=soft"], "float", "RP2040"),
    ("M4, float (software)", "cortex-m4f", ["-mcpu=cortex-m4", "-mfloat-abi=soft"], "float", "STM32F4 built without FPU"),
    ("M4F, float (FPU)", "cortex-m4f", ["-mcpu=cortex-m4", "-mfpu=fpv4-sp-d16", "-mfloat-abi=hard"], "float", "STM32F405"),
    ("M4F, double (software)", "cortex-m4f", ["-mcpu=cortex-m4", "-mfpu=fpv4-sp-d16", "-mfloat-abi=hard"], "double", "STM32F405"),
    ("M7, double (FPU)", "cortex-m7", ["-mcpu=cortex-m7", "-mfpu=fpv5-d16", "-mfloat-abi=hard"], "double", "STM32H743"),
]


def build(tag, flags, real, n):
    BUILD.mkdir(parents=True, exist_ok=True)
    elf = BUILD / f"{tag}_{n}.elf"
    cmd = [str(GCC), "-mthumb", *flags, "-O2", "-ffreestanding", "-nostdlib",
           f"-DREAL={real}", f"-DN={n}", "-T", str(HERE / "bench.ld"),
           str(HERE / "quat.c"), "-lgcc", "-o", str(elf)]
    subprocess.run(cmd, check=True)
    return elf


def count(core, elf):
    repl = BUILD / f"{core}.repl"
    repl.write_text((HERE / "core.repl.in").read_text().replace("@CPU@", core))
    script = BUILD / "count.resc"
    script.write_text("\n".join([
        'mach create "bench"', f"machine LoadPlatformDescription @{repl}",
        f"sysbus LoadELF @{elf}", 'emulation RunFor "0.2"',
        'echo "COUNT"', "cpu ExecutedInstructions", "quit"]) + "\n")
    env = dict(os.environ, HOME=str(HOME), TMPDIR=str(HOME / "tmp"))
    (HOME / "tmp").mkdir(parents=True, exist_ok=True)
    r = subprocess.run(["nice", "-n", "10", "./renode", "--disable-xwt", "--console", "--plain", str(script)],
                       cwd=RENODE_DIR, env=env, capture_output=True, text=True, timeout=90)
    m = re.search(r"COUNT\s*\n\s*(0x[0-9A-Fa-f]+|\d+)", r.stdout)
    if not m:
        print(r.stdout[-2000:])
        sys.exit("could not read the instruction count")
    return int(m.group(1), 0)


def main():
    RES.mkdir(exist_ok=True)
    rows = []
    for name, core, flags, real, chip in VARIANTS:
        tag = re.sub(r"[^a-z0-9]+", "_", name.lower()).strip("_")
        n1 = count(core, build(tag, flags, real, 1000))
        n0 = count(core, build(tag, flags, real, 0))
        per = (n1 - n0) / 1000
        rows.append((name, chip, per))
        print(f"  {name:24s} {per:7.1f} instructions per step   ({chip})")
    base = next(p for n, c, p in rows if n.startswith("M4F, float"))
    with open(RES / "fpu_bench.csv", "w") as f:
        f.write("variant,example,instr_per_step,ratio_to_m4f_float\n")
        for name, chip, per in rows:
            f.write(f"\"{name}\",\"{chip}\",{per:.1f},{per / base:.2f}\n")
    for d in (HOME / "tmp").glob("renode-*"):
        shutil.rmtree(d, ignore_errors=True)
    print("wrote results/fpu_bench.csv")


if __name__ == "__main__":
    main()

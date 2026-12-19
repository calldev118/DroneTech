"""Host tests of RD-2's TFmini code (Lab 26.2, Section 26.7): no drone, no simulator.

1. test_parser.cpp, compiled twice with the system g++ and the sanitizers on:
     plain        x86 rules: a plain `char` is signed
     unsigned     -funsigned-char: the Arm rule, as on a Pixhawk
   PX4's parser is compiled straight from tools/sitl/PX4-Autopilot (only read).
2. The same file at -O2 -DBENCH: RD-2's C++ parser time per frame.
3. rd2lua -p on every Lua script (syntax), then test_lua_driver.lua: the Lua driver
   in ArduPilot's own Lua with mock bindings (build_host_lua.sh builds rd2lua),
   including the 10,000-instruction limit; rd2_tfmini_v1.lua must fail that one.
4. If the Arm GCC of Chapter 15 is in tools/arm: arm_char_rule.cpp for the Cortex-M7
   (a plain char must be unsigned there) and the code size of both parsers.
Writes results/parser.json. Exit code 0 only if every test passes.
"""
import json
import subprocess
import sys
from pathlib import Path

HERE = Path(__file__).resolve().parent
BOOK = HERE.parents[2]
PX4_TF = BOOK / "tools/sitl/PX4-Autopilot/src/drivers/distance_sensor/tfmini"
RD2_TF = HERE.parent / "px4/src/rd2_tfmini"
OUT = BOOK / "tools/sitl/run-ch26/tests"
RES = HERE.parent / "results"
SCRIPTS = HERE.parent / "ardupilot/scripts"
RD2LUA = BOOK / "tools/sitl/run-ch26/lua/rd2lua"
ARM = sorted((BOOK / "tools/arm").glob("*/bin/arm-none-eabi-g++"))
M7 = ["-std=c++17", "-O2", "-mcpu=cortex-m7", "-mthumb", "-mfpu=fpv5-d16", "-mfloat-abi=hard",
      "-fno-exceptions", "-fno-rtti"]


def build_and_run(name, extra):
    OUT.mkdir(parents=True, exist_ok=True)
    exe = OUT / f"test_parser_{name}"
    cmd = ["g++", "-std=c++17", "-O1", "-g", "-Wall", "-Wextra",
           "-fsanitize=address,undefined", "-fno-sanitize-recover=all",
           f"-I{RD2_TF}", f"-I{PX4_TF}", *extra,
           str(HERE / "test_parser.cpp"), str(PX4_TF / "tfmini_parser.cpp"), "-o", str(exe)]
    subprocess.run(cmd, check=True)
    p = subprocess.run([str(exe)], capture_output=True, text=True)
    rows = [json.loads(line) for line in p.stdout.splitlines() if line.startswith("{")]
    return p.returncode, rows, p.stderr


def bench_cpp():
    exe = OUT / "bench_parser"
    subprocess.run(["g++", "-std=c++17", "-O2", "-DBENCH", f"-I{RD2_TF}", f"-I{PX4_TF}",
                    str(HERE / "test_parser.cpp"), str(PX4_TF / "tfmini_parser.cpp"),
                    "-o", str(exe)], check=True)
    out = subprocess.run([str(exe)], capture_output=True, text=True, check=True).stdout
    return json.loads(out.strip().splitlines()[-1])


def lua_tests():
    if not RD2LUA.exists():
        subprocess.run(["bash", str(HERE / "build_host_lua.sh")], check=True)
    scripts = sorted(str(f) for f in SCRIPTS.glob("*.lua"))
    syn = subprocess.run([str(RD2LUA), "-p", *scripts], capture_output=True, text=True)
    p = subprocess.run([str(RD2LUA), "test_lua_driver.lua", str(SCRIPTS / "rd2_tfmini.lua"),
                        "rd2_tfmini_v1.lua"],
                       cwd=HERE, capture_output=True, text=True)
    print(p.stdout.rstrip())
    line = [x for x in p.stdout.splitlines() if x.startswith("lua json ")]
    res = json.loads(line[-1][9:]) if line else {}
    res["syntax_ok"] = syn.returncode == 0
    res["syntax_checked"] = len(scripts)
    print(f"Lua syntax: {len(scripts)} scripts, {'OK' if syn.returncode == 0 else syn.stderr}")
    return syn.returncode == 0 and p.returncode == 0, res


def arm_check():
    if not ARM:
        return {"skipped": "no Arm GCC in tools/arm"}
    gpp = ARM[-1]
    size = gpp.parent / "arm-none-eabi-size"
    res = {"compiler": gpp.parents[1].name}
    for name, src, inc in (("rd2", HERE / "arm_char_rule.cpp", RD2_TF),
                           ("px4", PX4_TF / "tfmini_parser.cpp", PX4_TF)):
        obj = OUT / f"arm_{name}.o"
        p = subprocess.run([str(gpp), *M7, f"-I{inc}", "-c", str(src), "-o", str(obj)],
                           capture_output=True, text=True)
        res[name + "_compiles"] = p.returncode == 0
        if p.returncode == 0:
            out = subprocess.run([str(size), str(obj)], capture_output=True, text=True).stdout
            res[name + "_text_bytes"] = int(out.splitlines()[1].split()[0])
    # the same static_assert on this computer must fail: x86's char is signed
    p = subprocess.run(["g++", "-std=c++17", "-fsyntax-only", f"-I{RD2_TF}",
                        str(HERE / "arm_char_rule.cpp")], capture_output=True, text=True)
    res["host_char_signed"] = "plain char is signed here" in p.stderr
    print(f"Arm: char unsigned there {res.get('rd2_compiles')}, signed here "
          f"{res['host_char_signed']}; code {res.get('rd2_text_bytes')} / "
          f"{res.get('px4_text_bytes')} bytes")
    return res


def main():
    res, ok = {}, True
    for name, extra in (("plain", []), ("unsigned", ["-funsigned-char"])):
        rc, rows, err = build_and_run(name, extra)
        ok &= rc == 0 and not err.strip()
        res[name] = rows
        for r in rows:
            if "case" in r:
                print(f"{name:8s} {r['case']:38s} RD-2 {r['rd2_good']:6d} good "
                      f"{r['rd2_wrong']:3d} wrong | PX4 {r['px4_good']:6d} good "
                      f"{r['px4_wrong']:5d} wrong (of {r['frames']})")
            else:
                print(f"{name:8s} unit tests failed: {r['unit_tests_failed']}")
        if err.strip():
            print(err)
    res["bench_cpp"] = bench_cpp()
    print(f"C++ parser: {res['bench_cpp']['ns_per_frame']} ns per frame (-O2)")
    lua_ok, res["lua"] = lua_tests()
    ok &= lua_ok
    res["arm"] = arm_check()
    ok &= res["arm"].get("rd2_compiles", True) and res["arm"].get("host_char_signed", True)
    RES.mkdir(exist_ok=True)
    (RES / "parser.json").write_text(json.dumps(res, indent=1))
    print("ALL PASS" if ok else "FAILURES")
    return 0 if ok else 1


if __name__ == "__main__":
    sys.exit(main())

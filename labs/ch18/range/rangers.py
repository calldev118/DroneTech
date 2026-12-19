"""Range, flow, depth and radar numbers (Chapter 18, Worked examples 18.13 to 18.15).

  python3 labs/ch18/range/rangers.py
"""
import math
import sys
from pathlib import Path

LAB = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(LAB))
import sensors as S   # noqa: E402

RES = LAB / "results"
C = 299792458.0


def sound_speed(t_c):
    return 331.3 * math.sqrt(1 + t_c / 273.15)


def main():
    RES.mkdir(exist_ok=True)
    lines = ["Ultrasonic (HC-SR04: 2 cm - 4 m, 40 kHz, 15 deg):"]
    for t in (10, 25, 40):
        lines.append(f"  speed of sound at {t} C: {sound_speed(t):.1f} m/s")
    echo = 2 * 2.0 / sound_speed(40)          # true 2.00 m in 40 C air
    lines.append(f"  a 2.00 m echo at 40 C takes {echo * 1e3:.2f} ms; read with 340 m/s: "
                 f"{echo * 340 / 2:.3f} m")
    lines.append(f"  timing for 1 mm of range: {2e-3 / sound_speed(25) * 1e6:.2f} us (sound), "
                 f"{2e-3 / C * 1e12:.2f} ps (light)")
    for name, fov in (("HC-SR04", S.HCSR04["beam_deg"]), ("VL53L1X", S.VL53L1X["fov_deg"]),
                      ("TFmini-S", S.TFMINI_S["fov_deg"])):
        d = [2 * h * math.tan(math.radians(fov / 2)) for h in (1, 4, 10)]
        lines.append(f"  {name:8s} {fov:2d} deg: spot {d[0]:.2f} m at 1 m, {d[1]:.2f} m at 4 m, "
                     f"{d[2]:.2f} m at 10 m")
    lines.append("Optical flow (flow = v/h - rotation rate):")
    for h, v in ((0.5, 1.0), (2.0, 1.0), (10.0, 1.0)):
        lines.append(f"  height {h:4.1f} m, speed {v} m/s: {v / h:.3f} rad/s = "
                     f"{math.degrees(v / h):.1f} deg/s")
    lines.append(f"  pitching at 20 deg/s with no gyro correction at 2 m looks like "
                 f"{math.radians(20) * 2:.2f} m/s")
    lines.append(f"  a 10 % height error makes a 10 % velocity error: 1 m/s reads 1.10 or 0.91 m/s")
    lines.append("Stereo depth: dZ = Z^2 dd / (f B), f = 700 px, B = 0.10 m, dd = 0.25 px:")
    for z in (2, 5, 10, 20):
        lines.append(f"  Z = {z:2d} m: depth error {z * z * 0.25 / (700 * 0.10):.2f} m")
    lines.append("FMCW radar: range resolution c / (2 B):")
    for bw in (0.25e9, 1e9, 4e9):
        lines.append(f"  bandwidth {bw / 1e9:.2f} GHz: {C / (2 * bw) * 100:.1f} cm")
    lines.append(f"  60 GHz wavelength {C / 60e9 * 1000:.2f} mm, 77 GHz {C / 77e9 * 1000:.2f} mm")
    txt = "\n".join(lines)
    (RES / "rangers.txt").write_text(txt + "\n")
    print(txt)


if __name__ == "__main__":
    main()

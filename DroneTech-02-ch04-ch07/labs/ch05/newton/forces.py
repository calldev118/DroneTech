"""Newton's laws on RD-2 (book Chapter 5, section 5.1).

  python3 forces.py

Hover, climb, tilt-to-accelerate, holding against wind, the air the rotors throw down
(third law and momentum), and the force of a landing (impulse).
"""
import math
import pathlib
import sys

sys.path.insert(0, str(pathlib.Path(__file__).resolve().parents[1]))
import rd2  # noqa: E402

M, G = rd2.MASS, rd2.G
W = M * G

if __name__ == "__main__":
    print(f"Weight W = m g = {M} x {G} = {W:.2f} N; hover thrust per motor {W / 4:.2f} N")

    print("\nSecond law, vertical: T - W = m a")
    for a in (0.0, 1.0, 2.0, 4.0, -2.0):
        T = M * (G + a)
        print(f"  a = {a:+4.1f} m/s^2 -> total thrust {T:5.2f} N ({T / W:4.2f} x weight)")

    print("\nTilt to accelerate (thrust tilted by theta, height held):")
    for deg in (5, 10, 20, 30, 45):
        th = math.radians(deg)
        print(f"  {deg:2d} deg: forward a = g tan = {G * math.tan(th):5.2f} m/s^2, "
              f"thrust needed {W / math.cos(th):5.2f} N (+{(1 / math.cos(th) - 1) * 100:4.1f} %)")

    print("\nFirst law with drag: steady flight needs tan(theta) = D / W, D = 0.5 rho CdA v^2")
    for v in (5, 8, 10, 15, 20):
        D = 0.5 * rd2.RHO0 * rd2.CDA * v * v
        print(f"  {v:2d} m/s: drag {D:5.2f} N -> tilt {math.degrees(math.atan2(D, W)):4.1f} deg")

    T = W / 4
    vi = rd2.induced_velocity(T)
    mdot = rd2.RHO0 * rd2.DISK_A * vi
    print(f"\nThird law and momentum, one rotor: induced velocity {vi:.2f} m/s at the disk, "
          f"{2 * vi:.2f} m/s far below")
    print(f"  air mass flow {mdot:.3f} kg/s; momentum flux mdot x 2 v_i = {mdot * 2 * vi:.2f} N "
          f"= the thrust")
    print(f"  all four rotors push {4 * mdot:.2f} kg of air down every second: RD-2's own mass "
          f"every {M / (4 * mdot):.2f} s")

    print("\nImpulse: landing on legs that give way by d (constant deceleration v^2 / 2d)")
    for v, d in ((0.5, 0.01), (1.0, 0.01), (2.0, 0.01), (2.0, 0.03), (5.0, 0.01)):
        a = v * v / (2 * d)
        F = M * (G + a)
        print(f"  {v:.1f} m/s onto {d * 100:.0f} cm: deceleration {a:6.1f} m/s^2 = {a / G:4.1f} g, "
              f"force on the legs {F:6.0f} N, lasting {v / a * 1000:5.1f} ms")

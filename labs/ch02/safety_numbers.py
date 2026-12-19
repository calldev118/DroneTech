"""Chapter 2 lab — the numbers behind drone safety.

Every number printed in Chapter 2's worked examples comes from this file:
  2.1  a dead short across a charged 4S LiPo (current, power, heating rate)
  2.2  battery energy, charging current and the airline watt-hour limits
  2.3  propeller tip speed compared with a ceiling fan and a mixer grinder
  2.4  wind speed at flying height from a reading taken at head height
  2.5  ground sample distance: how many pixels a person's face covers

Run:  python3 safety_numbers.py
Change any input in a function call at the bottom and run again.
Needs only the Python standard library.
"""
import math

G = 9.81  # gravity [m/s^2]


# ------------------------------------------------------------ 2.1 short circuit
def short_circuit(v_pack, r_int_ohm, r_ext_ohm, mass_kg, c_J_per_kgK=1000.0):
    """Dead short: Ohm's law with the battery's own resistance in the loop."""
    i_A = v_pack / (r_int_ohm + r_ext_ohm)          # loop current
    p_ext_W = i_A ** 2 * r_ext_ohm                  # heat in the spanner / wire
    p_int_W = i_A ** 2 * r_int_ohm                  # heat inside the cells
    dT_per_s = p_int_W / (mass_kg * c_J_per_kgK)    # pack heating rate [K/s]
    return i_A, p_ext_W, p_int_W, dT_per_s


# ------------------------------------------------------------ 2.2 battery energy
def pack_energy_Wh(cells, capacity_mAh, v_cell=3.7):
    """Energy on the label: nominal voltage × capacity (Wh = V × Ah)."""
    return cells * v_cell * capacity_mAh / 1000.0


def airline_rule(wh):
    """IATA passenger rule for a spare lithium-ion battery (cabin bag only)."""
    if wh <= 100:
        return "cabin bag, no approval needed"
    if wh <= 160:
        return "cabin bag, airline approval, max 2 spares"
    return "forbidden as passenger baggage"


# ------------------------------------------------------------ 2.3 tip speed
def tip_speed(diameter_m, rpm):
    """Speed of the blade tip: circumference × revolutions per second."""
    return math.pi * diameter_m * rpm / 60.0


# ------------------------------------------------------------ 2.4 wind gradient
def wind_at(h_m, v_ref, h_ref=2.0, alpha=1 / 7):
    """Power-law wind profile; alpha = 1/7 over open, flat ground."""
    return v_ref * (h_m / h_ref) ** alpha


def max_height(v_limit, v_ref, gust_factor=1.4, h_ref=2.0, alpha=1 / 7):
    """Highest height where the gusts stay below v_limit."""
    return h_ref * (v_limit / (gust_factor * v_ref)) ** (1 / alpha)


# ------------------------------------------------------------ 2.5 GSD
def gsd_m(height_m, sensor_w_mm, focal_mm, image_w_px):
    """Ground sample distance: ground width covered by one pixel [m/px]."""
    return height_m * sensor_w_mm / (focal_mm * image_w_px)


if __name__ == "__main__":
    print("Worked example 2.1 — dead short across a full 4S LiPo")
    i, pe, pi_, rate = short_circuit(v_pack=4 * 4.2, r_int_ohm=4 * 0.004,
                                     r_ext_ohm=0.004, mass_kg=0.52)
    print(f"  current          {i:8.0f} A")
    print(f"  heat in spanner  {pe:8.0f} W")
    print(f"  heat in pack     {pi_:8.0f} W")
    print(f"  pack heats at    {rate:8.1f} K/s  -> +{5 * rate:.0f} K in 5 s")

    print("\nWorked example 2.2 — energy, charging and air travel")
    packs = [("1S 450 mAh (tiny whoop)", 1, 450), ("3S 2200 mAh", 3, 2200),
             ("4S 5000 mAh (RD-2)", 4, 5000), ("6S 10000 mAh", 6, 10000),
             ("14S 22000 mAh (10 L sprayer)", 14, 22000)]
    for name, s, mah in packs:
        wh = pack_energy_Wh(s, mah)
        print(f"  {name:30s} {wh:8.1f} Wh   {airline_rule(wh)}")
    e_J = pack_energy_Wh(4, 5000) * 3600
    print(f"  RD-2 pack: {e_J / 1000:.1f} kJ, enough to lift a 1,000 kg car "
          f"{e_J / (1000 * G):.1f} m")
    print(f"  1C charge: {5000 / 1000:.1f} A; power at the end of charge "
          f"{4 * 4.2 * 5.0:.0f} W")

    print("\nWorked example 2.3 — tip speeds")
    items = [("ceiling fan 1200 mm, 350 RPM", 1.2, 350),
             ("mixer grinder 80 mm blade, 18000 RPM", 0.08, 18000),
             ("RD-2 10-inch prop, hover 5200 RPM", 0.254, 5200),
             ("RD-2 10-inch prop, full 7200 RPM", 0.254, 7200),
             ("5-inch FPV prop, 30000 RPM", 0.127, 30000)]
    for name, d, rpm in items:
        v = tip_speed(d, rpm)
        print(f"  {name:38s} {v:6.1f} m/s  {v * 3.6:5.0f} km/h  Mach {v / 343:.2f}")

    print("\nWorked example 2.4 — wind at flying height (4 m/s measured at 2 m)")
    for h in (30, 60, 120):
        v = wind_at(h, 4.0)
        print(f"  {h:4d} m: {v:4.2f} m/s steady, gusts about {1.4 * v:4.1f} m/s")
    print(f"  gusts stay below 8 m/s up to {max_height(8.0, 4.0):.1f} m")

    print("\nWorked example 2.5 — how many pixels is a face? (1-inch, 8.8 mm, 5472 px)")
    for h, zoom in ((120, 1), (30, 1), (10, 1), (120, 7)):
        g = gsd_m(h, 13.2, 8.8 * zoom, 5472)
        print(f"  {h:4d} m, zoom {zoom}x: GSD {g * 100:5.2f} cm/px, "
              f"a 15 cm face = {0.15 / g:5.1f} px")

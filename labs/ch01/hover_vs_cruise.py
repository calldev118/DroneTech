"""Chapter 1 lab — Why a multirotor uses about four times more power than a plane.

Compares the electrical power and flight time of two 2 kg drones that carry the
same battery:
  * a quadcopter that must hold its weight up with propellers (hover), and
  * a fixed-wing plane whose wing holds the weight while it cruises.

Run:  python hover_vs_cruise.py
Change the numbers in the INPUTS section and run again to explore.
Needs only the Python standard library.
"""
import math

# ------------------------------------------------------------------ INPUTS
mass_kg = 2.0            # all-up mass of either drone [kg]
g = 9.81                 # gravity [m/s^2]
rho = 1.225              # air density at sea level, 15 °C [kg/m^3]

# Quadcopter
n_rotors = 4
prop_diameter_in = 10.0  # propeller diameter [inch]
figure_of_merit = 0.65   # real rotor vs ideal rotor (0.6–0.75 for small props)

# Fixed-wing
lift_to_drag = 10.0      # L/D of a small fixed-wing drone (8–15)
cruise_speed = 15.0      # [m/s]  (54 km/h)
prop_efficiency = 0.65   # how much shaft power becomes thrust power

# Shared electrics and battery
motor_esc_eff = 0.80     # motor × ESC efficiency
cells = 4                # 4S LiPo
v_cell = 3.7             # nominal volts per cell [V]
capacity_mAh = 5000
usable_fraction = 0.80   # do not drain a LiPo below ~20 %


def hover_power_ideal(thrust_N, disk_area_m2, rho=rho):
    """Ideal (momentum-theory) power for one rotor to make `thrust_N`."""
    return thrust_N ** 1.5 / math.sqrt(2 * rho * disk_area_m2)


def quad_electrical_power(mass_kg, prop_diameter_in, n_rotors=n_rotors,
                          fm=figure_of_merit, eta=motor_esc_eff, rho=rho):
    weight_N = mass_kg * g
    thrust_each_N = weight_N / n_rotors
    radius_m = prop_diameter_in * 0.0254 / 2
    area_m2 = math.pi * radius_m ** 2
    p_ideal_W = n_rotors * hover_power_ideal(thrust_each_N, area_m2, rho)
    return p_ideal_W / (fm * eta), p_ideal_W, thrust_each_N, area_m2


def plane_electrical_power(mass_kg, ld=lift_to_drag, v=cruise_speed,
                           eta_p=prop_efficiency, eta=motor_esc_eff):
    weight_N = mass_kg * g
    drag_N = weight_N / ld
    p_aero_W = drag_N * v
    return p_aero_W / (eta_p * eta), p_aero_W, drag_N


if __name__ == "__main__":
    energy_Wh = cells * v_cell * capacity_mAh / 1000
    usable_Wh = energy_Wh * usable_fraction

    p_quad, p_quad_ideal, t_each, area = quad_electrical_power(mass_kg, prop_diameter_in)
    p_plane, p_plane_aero, drag = plane_electrical_power(mass_kg)

    print(f"Battery energy        : {energy_Wh:.1f} Wh  (usable {usable_Wh:.1f} Wh)")
    print("--- Quadcopter (hover)")
    print(f"Thrust per rotor      : {t_each:.3f} N")
    print(f"Disk area per rotor   : {area:.5f} m^2")
    print(f"Ideal hover power     : {p_quad_ideal:.1f} W")
    print(f"Electrical power      : {p_quad:.1f} W")
    print(f"Flight time           : {usable_Wh / p_quad * 60:.1f} min")
    print("--- Fixed-wing (cruise)")
    print(f"Drag                  : {drag:.3f} N")
    print(f"Aerodynamic power     : {p_plane_aero:.1f} W")
    print(f"Electrical power      : {p_plane:.1f} W")
    print(f"Flight time           : {usable_Wh / p_plane * 60:.1f} min")
    print(f"Power ratio quad/plane: {p_quad / p_plane:.2f}")

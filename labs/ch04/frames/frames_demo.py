"""Reference frames in practice (book Chapter 4, section 4.5).

  python3 frames_demo.py

1. How long is one degree of latitude and of longitude where you live?
2. Metres north/east -> latitude/longitude (the Lab 3.1 corner), and back.
3. NED (PX4, ArduPilot, MAVLink) <-> ENU (ROS) for a velocity.
4. A sensor soldered at an angle: PX4 starts the Pixhawk 6C's ICM-42688-P
   driver with "-R 6" (ROTATION_YAW_270) to turn its readings into the
   board's axes (boards/px4/fmu-v6c/init/rc.board_sensors).
"""
import math
import os
import sys

import numpy as np

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)),
                                "..", "rotations"))
import rotlib as rl                                            # noqa: E402

R_EARTH = 6378137.0          # WGS84 equatorial radius (m), as in Lab 3.1
PLACES = {"Chennai": (13.083, 80.270), "Hyderabad": (17.385, 78.487),
          "Delhi": (28.614, 77.209), "Leh": (34.152, 77.577),
          "CMAC (SITL home)": (-35.363262, 149.165237)}


def ne_to_latlon(lat0, lon0, north_m, east_m, r=R_EARTH):
    """Flat-Earth step: fine for the few kilometres a small drone flies."""
    dlat = north_m / r
    dlon = east_m / (r * math.cos(math.radians(lat0)))
    return lat0 + math.degrees(dlat), lon0 + math.degrees(dlon)


def latlon_to_ne(lat0, lon0, lat, lon, r=R_EARTH):
    north = math.radians(lat - lat0) * r
    east = math.radians(lon - lon0) * r * math.cos(math.radians(lat0))
    return north, east


def main():
    print("1. length of one degree:")
    for name, (lat, _) in PLACES.items():
        d_lat = math.radians(1) * R_EARTH
        d_lon = d_lat * math.cos(math.radians(lat))
        print(f"   {name:17s} latitude {d_lat / 1000:6.1f} km, "
              f"longitude {d_lon / 1000:6.1f} km")
    lat0, lon0 = PLACES["Hyderabad"]
    lat, lon = ne_to_latlon(lat0, lon0, 100.0, -50.0)
    print(f"2. 100 m north, 50 m west of ({lat0}, {lon0}) is "
          f"({lat:.7f}, {lon:.7f});")
    print("   and back: north %.3f m, east %.3f m"
          % latlon_to_ne(lat0, lon0, lat, lon))
    print(f"   1e-7 degree (MAVLink's integer unit) = "
          f"{math.radians(1e-7) * R_EARTH * 100:.2f} cm of latitude")
    v_ned = np.array([8.0, -2.0, -1.5])            # north, east, down (m/s)
    print(f"3. velocity NED {v_ned} -> ENU {rl.ned_to_enu(v_ned)} "
          f"(climbing at 1.5 m/s is z = -1.5 in NED, +1.5 in ENU)")
    R_chip_to_board = rl.rot_z(math.radians(270))
    a_chip = np.array([0.0, 9.81, 0.0])            # chip's y axis feels 1 g
    print(f"4. chip reads {a_chip} -> board axes "
          f"{np.round(R_chip_to_board @ a_chip, 3)} m/s^2")


if __name__ == "__main__":
    main()

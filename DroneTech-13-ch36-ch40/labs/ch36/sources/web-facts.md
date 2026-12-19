# Chapter 36: facts checked on the web and in the source code

Quotes are copied from the documents named; anything not found is marked ASSUMED in the
labs and the chapter.

## Helios HP03-2 (the opener)

- NASA, "Investigation of the Helios Prototype Aircraft Mishap", Volume I, Mishap Report
  (T. E. Noll, J. M. Brown, M. E. Perez-Davis et al., January 2004),
  https://www.nasa.gov/pdf/64317main_helios.pdf
  - HP01 used solar cells "spread across the upper surface of its 247-foot wingspan. On
    13 August 2001, this aircraft configuration reached an altitude of 96,863 feet, a world
    record for sustained horizontal flight by a winged aircraft."
  - HP03, for long-duration flight, added a hydrogen–air fuel cell: "three large masses
    (165 lb hydrogen fuel tanks mounted on the wing tip panels and the 520 lb fuel cell
    system mounted on the aircraft's centerline). These three masses weighed nearly 50
    percent of the weight of the HP01 flown in 2001."
  - "On 26 June 2003, HP03-2 took off at 10:06am local time from the Navy's Pacific Missile
    Range Facility (PMRF) located on the island of Kauai, Hawaii."
  - "At about 30 minutes into the flight, the aircraft encountered turbulence and morphed
    into an unexpected, persistent, high dihedral configuration. As a result of the
    persistent high dihedral, the aircraft became unstable in a very divergent pitch mode in
    which the airspeed excursions from the nominal flight speed about doubled every cycle of
    the oscillation."
  - The pilot asked for 1 ft/s more airspeed ("37 ft/sec to 38 ft/sec"); "The dihedral
    decreased slightly then grew past 30 feet." On the third occasion "the dihedral increased
    to an even higher magnitude of about 40 feet, and the pitch oscillation diverged rapidly."
  - "Above 30 feet of dihedral the pitch control law does not have sufficient authority to
    stabilize a pitch instability."
  - The pilot "remarked at 10:36:17 that he was 'in a phugoid of sorts, a big one'".
  - The aircraft was "accelerating to an airspeed approximately two-and-a-half times the
    maximum design airspeed"; leading-edge foam broke, solar cells and skin ripped off; it
    "impacted the ocean within the confines of the PMRF test range and was destroyed."
  - Root causes: "Lack of adequate analysis methods led to an inaccurate risk assessment of
    the effects of configuration changes leading to an inappropriate decision to fly an
    aircraft configuration highly sensitive to disturbances." "Configuration changes ...
    altered the aircraft from a spanloader to a highly point-loaded mass distribution on the
    same structure significantly reducing design robustness and margins of safety."
  - Recommendation: "Develop more advanced, multidisciplinary ... 'time-domain' analysis
    methods appropriate to highly flexible, 'morphing' vehicles."

## The wandering albatross (Section 36.1)

- P. L. Richardson and E. D. Wakefield, "Observations and models of across-wind flight speed
  of the wandering albatross", Royal Society Open Science, 2022,
  https://eprints.gla.ac.uk/284116/1/284116.pdf
  - "Their wings span up to approximately 3.5 m (the largest of all birds) with a large
    aspect ratio (approx. 12–15), giving them the largest glide ratio of any bird of
    approximately 21".
  - A "shoulder lock that mechanically holds their wings outstretched".
  - Model values: "cruise airspeed (16 m s−1) at maximum glide ratio (V/Vz)max = 21.2".

## Zipline (Section 36.9)

- E. Ackerman and M. Koziol, "In the Air With Zipline's Medical Delivery Drones", IEEE
  Spectrum, 30 April 2019,
  https://spectrum.ieee.org/in-the-air-with-ziplines-medical-delivery-drones
  - Launched from a "13-meter-long electric catapult powered by a bank of supercapacitors",
    "accelerating it to 100 kilometers per hour in half a second"; climbs to "a cruising
    altitude of 120 meters".
  - Recovery ("Tall Bob"): "two 10-meter-high towers", each with "a vertically mounted
    rotating arm", "a cable is strung between the arms"; the cable snags "a tiny metal hook
    below the Zip's tail" (a "3-centimeter metal hook") and the Zip is "pulled to a stop
    within a few meters". No landing gear.
  - Payload "only 1.3 kilograms" (next model "1.75 kg"); delivery by "a bright red box,
    which has a wax-paper parachute attached"; an emergency parachute if the Zip cannot
    return, in about "one in a thousand flights".
  - Not on the page (not used): mass, span, cruise speed, maximum range.

## ArduPlane 4.7.3 (tools/sitl/ardupilot, read in the source)

- libraries/AP_TECS/AP_TECS.cpp defaults: TECS_CLMB_MAX 5.0, TECS_SINK_MIN 2.0,
  TECS_TIME_CONST 5.0, TECS_THR_DAMP 0.5, TECS_INTEG_GAIN 0.3, TECS_VERT_ACC 7.0,
  TECS_SPDWEIGHT 1.0, TECS_PTCH_DAMP 0.3, TECS_SINK_MAX 5.0, TECS_LAND_ARSPD −1,
  TECS_PITCH_MAX 15, TECS_PITCH_MIN 0, TECS_LAND_SINK 0.25, TECS_HDEM_TCONST 3.0,
  TECS_FLARE_HGT 1.0.
- libraries/AP_L1_Control/AP_L1_Control.cpp: NAVL1_PERIOD 17, NAVL1_DAMPING 0.75,
  NAVL1_XTRACK_I 0.02, NAVL1_LIM_BANK 0. (Tools/autotest/models/plane.parm sets PERIOD 15.)
- libraries/AP_Landing/AP_Landing.cpp: LAND_PITCH_DEG 0, LAND_FLARE_ALT 3.0, LAND_FLARE_SEC
  2.0, LAND_PF_ALT 10.0, LAND_PF_SEC 6.0, LAND_PF_ARSPD 0, LAND_DISARMDELAY 20.
- ArduPlane/Parameters.cpp: TKOFF_THR_MINACC ("For hand launches and bungee launches this
  should be set to around 15"), TKOFF_THR_DELAY in 1/10 s ("no less than 2 (0.2 seconds)"
  for hand launches with pusher propellers; "such as 30" for bungees), TKOFF_THR_MAX_T 4 s,
  TKOFF_THR_MAX ("If this is zero then THR_MAX is used"), AIRSPEED_CRUISE/MIN/MAX/STALL,
  RTL_AUTOLAND ("If this is set to 0 and there is a DO_LAND_START ... you will get an arming
  check failure"; 2 = go directly to the landing sequence). Seen in SITL: "PreArm:
  DO_LAND_START set and RTL_AUTOLAND disable".
- libraries/APM_Control/AP_RollController.cpp: RLL2SRV_TCONST 0.5 s (range 0.4–1.0),
  RLL2SRV_RMAX 0, RLL_RATE_P/I/D/FF. KFF_RDDRMIX (rudder mix against adverse yaw).
- MAV_CMD_DO_CHANGE_ALTITUDE sets the next waypoint's altitude at once
  (GCS_MAVLINK_Plane::handle_change_alt_request, then reset_offset_altitude()).
- ALT_SLOPE_MIN 15 m (ArduPlane/Parameters.cpp: "the minimum altitude change for a waypoint
  before an altitude slope will be used instead of an immediate altitude change"; 0 turns it
  off). altitude.cpp set_offset_altitude_location(): larger changes are spread along the leg.
  Lab 36.5's TECS test sets it to 0, or its first climb starts from 55 m.
- LAND_WIND_COMP 50 % (AP_Landing.cpp: "Headwind speed component multiplied by this parameter
  is added to TECS_LAND_ARSPD command"); AP_Landing_Slope.cpp adds ahrs.head_wind() × it.
- AP_TECS.cpp _update_pitch(): SEB_dem = SPE_dem × SPE_weighting − SKE_dem × SKE_weighting,
  SKE_weighting = TECS_SPDWEIGHT, SPE_weighting = 2 − it, each then capped at 1; the weight
  is forced to 0 without airspeed and to 2 when underspeed, in take-off, aborted landing or
  gliding.
- AP_L1_Control.cpp: L1 distance = 0.3183099 × damping × period × ground speed;
  lateral acceleration = 4 damping² × V² / L1 × sin(Nu).

## ArduPilot SITL plane model (libraries/SITL/SIM_Plane.cpp, SIM_Aircraft.cpp)

- SIM_WIND_T 0 (square law) and SIM_WIND_T_ALT 60 m (SITL.cpp): the wind reaches full
  strength at 60 m and decays below it, so the landing headwind shrinks near the ground.
- SIM_RATE_HZ: 1,200 Hz by default in SITL; Lab 36.5 uses 600 Hz. On the ground the height is
  reset every step while the upward speed is kept (up to 1 mm per step), which at 1,200 Hz
  held RD-3's pod on the ground in a crosswind; at 600 Hz every launch succeeded.

- `--model plane:<file>.json` loads coefficients (s, b, c, c_lift_*, c_drag_*, c_y_*, c_l_*,
  c_m_*, c_n_*, alpha_stall, mcoeff, oswald, CGOffset ...); defaults are a 2 kg trainer.
- mass = 2.0 kg; thrust_scale = mass × g / 0.7 (28 N at full throttle), thrust independent of
  airspeed; control inputs are normalised −1 to 1 (deltaa_max etc. are read but not used);
  the moments from getTorque() are used directly as angular accelerations.
- Launcher (servo 7 > 1,700 µs): -catapult 15 m/s² for 2 s, -bungee 7 m/s² for 4 s, -throw
  25 m/s² for 0.4 s.
- Ground (GROUND_BEHAVIOR_FWD_ONLY): roll zeroed, pitch limited to ≥ 0 above 5 m/s, gyro
  zeroed, forward-only motion; planes slow by 0.3 × speed per second on the ground.

## PX4 v1.18.0 (tools/sitl/PX4-Autopilot, read in the source)

- src/modules/fw_mode_manager/fw_mode_manager_params.yaml: NPFG_PERIOD 10.0 s, NPFG_DAMPING
  0.7, NPFG_LB_PERIOD 1, NPFG_UB_PERIOD 1 ("Adapts period to maintain track keeping in
  variable winds and path curvature"), NPFG_ROLL_TC 0.5 s, NPFG_SW_DST_MLT 0.32,
  NPFG_PERIOD_SF 1.5; FW_T_SPDWEIGHT.
- src/modules/fw_lateral_longitudinal_control/fw_lat_long_params.yaml: FW_T_ALT_TC,
  FW_T_TAS_TC, FW_T_PTCH_DAMP, FW_T_THR_DAMPING, FW_T_SINK_MAX ...; the NPFG library is in
  src/lib/npfg.

## ASSUMED in the labs

- Mapping camera: 24 MP APS-C (6000 × 4000, 3.92 µm), 20 mm lens, 270 g (Chapter 8's mass).
- Aileron span 50–95 % of the half-span, 25 % chord; rudder 35 % of the fin chord; fin
  height 0.20 m; tail plane 0.05 m above the wing. Throws (rd3.THROWS): ailerons ±15°,
  elevator ±12°, rudder ±20° (chosen in Lab 36.3, not measured).
- Real/ideal flap effectiveness 0.5/0.66 (Chapter 8's τ against thin-airfoil theory).
- Servo classes (9 g 1.6 kg·cm, 17 g 3.5 kg·cm, 25 g 6.0 kg·cm), servo arm 12 mm, horn 16 mm.
- Flying-wing static margin 8 %; Iyy of RD-3W from an assumed layout.
- Parachute Cd 1.5 on the canopy's flat area; grass friction μ 0.4.
- Hand-throw speed of a running adult about 10 m/s; 12 min of a flight for launch, climb,
  transit and landing.

## History (web, read 2026-12-18)

- TECS: A. A. Lambregts (Boeing Commercial Airplane Company), "Functional Integration of
  Vertical Flight Path and Speed Control Using Energy Principles", NASA Aircraft Controls
  Workshop, October 1983 (ntrs.nasa.gov 19840012520); AIAA Paper 83-2239. NASA CR-178285
  (ntrs.nasa.gov 19870017485): developed under Boeing IR&D 1979–1982, flight-tested on NASA
  Langley's Transport Systems Research Vehicle, a modified Boeing 737.
- T. Stastny and R. Siegwart, "On Flying Backwards: Preventing Run-away of Small, Low-speed,
  Fixed-wing UAVs in Strong Winds", IROS 2019 (arXiv 1908.01381): winds near or above the
  nominal airspeed; calls L1 guidance perhaps the most widely used on small fixed wings.

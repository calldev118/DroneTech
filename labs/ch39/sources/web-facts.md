# Chapter 39: facts from outside sources (checked 18 December 2026)

## NASA Genesis sample-return capsule (the chapter's story)

Genesis Mishap Investigation Board Report, Volume I, NASA, 2005 (231 pages),
https://www.nasa.gov/pdf/149414main_Genesis_MIB.pdf (read with pdftotext):

- "On September 8, 2004 the Genesis sample return capsule drogue parachute did not
  deploy during entry, descent, and landing operations over the Utah Test and Training Range."
- "The Board determined the proximate (or direct) cause of the mishap to be that the
  G-switch sensors were in an inverted orientation, per an erroneous design, and were unable
  to sense sample return capsule deceleration during atmospheric entry and initiate parachute
  deployments."
- "the switches were installed in accordance with the design drawings"
- "struck the desert floor at 193 mph (311 kph)"
- Root cause 1.1 facts: "A centrifuge test to verify the directionality of the G-switch
  sensors had been planned, but was deleted in favor of drawing inspections."
- "The “unit test” did not verify orientation, only continuity."
- The only record of the deletion was one bullet at two management reviews: "SRC AU 3-g test
  approach validated; moved to unit test; separate test not required."

- Root cause category 5 is "Failure to “Test as You Fly”"; the summary says "Several
  issues led to the lack of proper testing of the G-switch sensors, including a failure to
  treat the G-switches as sensors" and recommends "a “test as you fly” plan and a
  “phasing test plan”". Root cause 5.1: "G-switch sensor not identified as having a
  critical alignment in the Pointing and Alignment Document (Phasing Test Plan)."
- "Launched August 8, 2001, Genesis was positioned approximately one million miles from the
  Earth orbiting the Earth-Sun libration point L1 [...] It remained in a libration point
  orbit for 28 months." After the crash "the gold foil collector was undamaged and in
  excellent condition"; the clean-room team found "some almost whole sapphire and coated
  sapphire collectors and a metallic glass collector"; "The polished aluminum collector was
  misshapen by the impact."
- The summary also names "inappropriate faith in heritage designs" (the design came from
  Stardust).
- Glossary, MAR: "Mid-air recovery. The Genesis SRC was intended to be captured during its
  descent on a parafoil by a waiting helicopter." The mission's purpose: "to collect
  samples of solar wind and return them to Earth."

Photo: File:Genesis crash site scenery.jpg (USAF 388th Range Squadron, public domain).

## ArduPilot (source tree tools/sitl/ardupilot, ArduCopter 4.7.3, and the wiki)

- Motor test order. AP_MotorsMatrix.cpp, quad X table: {45, CCW, 1}, {-135, CCW, 3},
  {-45, CW, 4}, {135, CW, 2} (angle, yaw factor, test order): test A, B, C, D = motors
  1, 4, 2, 3. PLUS table: {90, CCW, 2}, {-90, CCW, 4}, {0, CW, 1}, {180, CW, 3}.
- Tools/autotest/default_params/copter.parm starts with "FRAME_TYPE 0" (plus).
- Wiki, https://ardupilot.org/copter/docs/connect-escs-and-motors.html: "The first motor to
  spin will be the one located directly forward in the case of + configuration, or the first
  motor to the right of straight forward in the case of X configuration." "The motor test
  will then proceed in a clockwise rotation." "Take off your props first!" "Motor Direction
  is reversed simply by interchanging two of the three ESC to motor power leads."
- Battery monitor: AP_BattMonitor_Analog.cpp: current_amps = (voltage_average() -
  _curr_amp_offset) * _curr_amp_per_volt.
- SITL's simulated power module: AP_HAL_SITL/SITL_State_common.cpp, "assume 3DR power
  brick": voltage_pin_voltage = (voltage / 10.1f); current_pin_voltage = current/17.0f.
- RC failsafe: ArduCopter/events.cpp announce_failsafe("Radio", "Disarming") sends
  "%s Failsafe - %s".
- VIBE: AP_InertialSensor::calc_vibration_and_clipping, 5 Hz floor filter
  (AP_INERTIAL_SENSOR_ACCEL_VIBE_FLOOR_FILT_HZ), square, 2 Hz filter
  (AP_INERTIAL_SENSOR_ACCEL_VIBE_FILT_HZ), square root in get_vibration_levels().
  ICM-42688 clip limit (16.0f - 0.5f) * GRAVITY_MSS in AP_InertialSensor_Invensensev3.cpp.
- Wiki, https://ardupilot.org/copter/docs/common-measuring-vibration.html: "Vibration levels
  below 30m/s/s are normally acceptable." "levels above 60m/s/s nearly always have problems
  with position or altitude hold." "Ideally these should be zero for the whole flight but
  low numbers (<100) are likely ok".
- Notch: Filter/NotchFilter.cpp calculate_A_and_Q: A = 10^(-att/40); octaves =
  log2(f/(f - bw/2)) * 2; Q = sqrt(2^octaves)/(2^octaves - 1). HarmonicNotchFilter.cpp
  BW description: "The ratio of base frequency to bandwidth determines the notch quality
  factor and is fixed across harmonics."

## Motor

- T-Motor MN2212 V2.0 KV780: stator 22 x 13 mm, 9N12P (12 magnet poles) per the maker's and
  retailers' listings, e.g. https://store.tmotor.com/product/mn2212-v2-motor-navigator-type.html
  and https://www.getfpv.com/tiger-motor-mn2212-780kv-v2-0.html -> SERVO_BLH_POLES 12 (R68).

## ASSUMED in the labs (typical values, measure your own)

- Bulb P21W: 2,850 K at 12 V; filament heat capacity for a ~0.1 s warm-up.
- ESC start-up tones: +1 A for 0.15 s, three times.
- Power module spread: 4 % on the current scale, 12 mV offset.
- Clamp meter +-(2 % + 0.1 A); 3.5-digit multimeter +-(0.8 % + 3 counts) on 200 ohm.
- Load cell nonlinearity 0.03 % FS, hysteresis 0.02 % FS, noise 0.25 g.
- Arm mode 226 Hz with the real clamp (FEA 236-240 Hz), damping ratio 0.02.
- Vibration amplitudes of the tied-down record.
- BEC 2 board 66 C/W, time constants 25 s and 300 s, psi_JT 4 C/W.
- Lines: polyester braid 3 % stretch at 2.4 kN; paracord 30 % at 2.45 kN; shock cord 100 %
  at about 100 N.

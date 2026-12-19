"""Shared sensor numbers for Chapter 18 (Sensors and IMU Engineering).

Every figure here is either from a datasheet (source given), from an earlier
chapter, or marked ASSUMED.  The other Chapter 18 programs import this file,
so a number is changed in one place only.
"""
import math

G0 = 9.80665                      # standard gravity, m/s^2
DEG = math.pi / 180.0

# --- IMUs -----------------------------------------------------------------
# TDK ICM-42688-P (Chapter 4 and Chapter 15): RD-1's IMU, also on Pixhawk 6C.
ICM42688 = dict(
    gyro_nd_dps=0.0028,           # rate noise density, (deg/s)/sqrt(Hz)
    accel_nd_ug=70.0,             # accel noise density, micro-g/sqrt(Hz)
    gyro_fs_dps=2000.0,           # largest gyro range, deg/s
    gyro_lsb_per_dps=16.4,        # 32768 / 2000
    accel_fs_g=16.0,              # largest accel range
    accel_lsb_per_g=2048.0,       # 32768 / 16
)
# ASSUMED for the simulations (not datasheet values): a typical consumer
# MEMS IMU of this class.  Lab 18.1 shows how to measure them for your part.
ICM42688_ASSUMED = dict(
    gyro_bias_instab_dph=4.0,     # bias instability, deg/h
    gyro_rrw_dps_rts=1e-4,        # rate random walk K, (deg/s)/sqrt(s)
    accel_bias_instab_ug=40.0,    # micro-g
    accel_rrw_ms2_rts=4e-5,       # (m/s^2)/sqrt(s)
)

# Bosch BMI088 (product page, bosch-sensortec.com): IMU on many Pixhawk boards.
BMI088 = dict(gyro_nd_dps=0.014, accel_nd_ug=175.0,
              accel_ranges_g=(3, 6, 12, 24), gyro_ranges_dps=(125, 250, 500, 1000, 2000))

# --- Barometer: TE MS5611-01BA03 (datasheet 06/2017) -----------------------
MS5611 = dict(
    osr=(256, 512, 1024, 2048, 4096),
    res_mbar=(0.065, 0.042, 0.027, 0.018, 0.012),      # RMS resolution
    conv_ms_typ=(0.54, 1.06, 2.08, 4.13, 8.22),        # conversion time, typical
    conv_ms_max=(0.60, 1.17, 2.28, 4.54, 9.04),
    acc_25C_mbar=1.5,             # absolute accuracy at 25 C, 750 mbar
    error_band_mbar=2.5,          # -20..85 C, 450..1100 mbar, autozero at one point
    long_term_mbar_per_yr=1.0,
    range_mbar=(10.0, 1200.0),
)

# --- Airspeed: TE MS4525DO (datasheet 07/2023) ------------------------------
MS4525 = dict(
    psi_range=1.0,                # 001PD: -1..+1 psi differential
    counts_min=1638, counts_max=14746,   # output type A: 10 % .. 90 % of 16383
    bits=14,
    accuracy_pct_span=0.25,
    total_error_band_pct_span=1.0,
    i2c_addr=0x28,                # interface type I
)
PSI_TO_PA = 6894.757              # as in ArduPilot AP_Airspeed_MS4525.cpp

# --- Range sensors ----------------------------------------------------------
VL53L1X = dict(max_range_m=4.0, rate_hz=50, fov_deg=27, wavelength_nm=940)   # ST datasheet
HCSR04 = dict(range_m=(0.02, 4.0), freq_khz=40, beam_deg=15)                 # module sheet
TFMINI_S = dict(range_m=(0.1, 12.0), accuracy_m=0.06, fov_deg=2,
                wavelength_nm=850)                                          # SparkFun page

# --- Place: Kartavya Path, New Delhi (the book's SITL home) -----------------
HOME = dict(lat=28.6129, lon=77.2295, alt_m=216.0)

# --- RD-2 numbers from earlier chapters ------------------------------------
RD2 = dict(hover_rpm=5002, poles=12, blades=2, mass_kg=1.8976)

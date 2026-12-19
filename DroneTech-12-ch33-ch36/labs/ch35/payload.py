"""RD-2's payload and the numbers Chapter 35 shares between its labs.

Every manufacturer's number is quoted in sources/web-facts.md with its page; numbers the
pages do not give are marked ASSUMED here and in the book.

The payload (R219): SIYI ZT6, a 3-axis gimbal pod with two cameras.
    Thermal: uncooled VOx microbolometer, 640 x 512, 8-14 um, 13 mm F1.0 fixed focus,
             30 frames/s, sensitivity "50MK" (the FAQ's word for NETD), temperature
             -20 to +150 C at +/-2 C (high gain) or 50 to 550 C at +/-5 C (low gain).
             Pixel pitch not stated: 12 um (ASSUMED; it gives 32.9 x 26.5 deg, the FAQ
             says 31.9 x 25.7 deg, 3 % less).
    Visible: Sony 1/2.7 inch CMOS, 8 MP, 3840 x 2160 at 30 frames/s, F2.8,
             84.5 deg horizontal and 93 deg diagonal field of view.
    Gimbal:  pitch -90 to +25 deg, yaw -270 to +270, roll -45 to +45;
             "Angular Vibration Range +/-0.01 deg".
    Body:    177 g (197 g with its anti-vibration board), 73.5 x 75 x 131.5 mm,
             11-25.2 V, 6.5 W average and 15 W peak, IP53, -10 to 50 C;
             video stored at 15 Mbit/s (H.265) on a microSD card.
"""
import math

# ------------------------------------------------------------------ the ZT6's thermal camera
TH_W, TH_H = 640, 512
TH_PITCH = 12e-6            # m, ASSUMED (not on the maker's pages)
TH_F = 13e-3                # m, spec page (one paragraph of the product page says 19 mm)
TH_FNUM = 1.0
TH_NETD = 0.050             # K ("50MK", FAQ)
TH_ACC = 2.0                # +/- C, high gain
TH_BAND = (8e-6, 14e-6)     # m
TH_FPS = 30
TH_TAU = 0.010              # s, microbolometer thermal time constant (ASSUMED, typical 8-12 ms)

# ------------------------------------------------------------------ the ZT6's visible camera
VIS_W, VIS_H = 3840, 2160
VIS_HFOV = math.radians(84.5)
VIS_FPX = (VIS_W / 2) / math.tan(VIS_HFOV / 2)   # focal length in pixels: 2,113
VIS_FNUM = 2.8
VIS_READOUT = 0.030         # s, rolling-shutter readout of the whole frame (ASSUMED)

# ------------------------------------------------------------------ the pod
ZT6_MASS = 0.197            # kg with the anti-vibration board
ZT6_MASS_BARE = 0.177
ZT6_SIZE = (0.0735, 0.075, 0.1315)   # m; which side is the height is ASSUMED (the last)
ZT6_P_AVG, ZT6_P_PEAK = 6.5, 15.0    # W
ZT6_VIN = (11.0, 25.2)               # V
ZT6_REC_BPS = 15e6                   # bit/s, H.265 recording

# ------------------------------------------------------------------ RD-2 (earlier chapters)
G = 9.80665
RD2_MASS_PI = 1.9826        # kg with the Pi 5 and the old 300 g payload (R181)
RD2_PAYLOAD_OLD = 0.300     # kg (R2, R72)
RD2_HOVER_W = 217.9         # W, RD-2 v3 in hover (Ch 14, 33)
RD2_SURVEY_V = 5.0          # m/s (R204)
RD2_SURVEY_H = 25.0         # m (R204)
RD2_LINE_SPACING = 10.0     # m (R204)
LINK_BPS = 9e6              # bit/s, RD-2's 5.8 GHz IP radio throughput (ASSUMED in Ch 27)

# ------------------------------------------------------------------ IEC TS 62446-3:2017, Table 1
IEC = dict(netd_k=0.1, max_cm_per_px=3.0, abs_err_k=2.0, band_um=(8, 14),
           spot_px=3, photo_mpix_for_640x480=9)

# ------------------------------------------------------------------ Livox Mid-360 (lidar)
MID360 = dict(points_s=200_000, range_10pct=40.0, range_80pct=70.0, mass=0.265,
              power=6.5, wavelength_nm=905, fov_v=(-7, 52), rate_hz=10)


def gsd(h, pitch=TH_PITCH, f=TH_F):
    """Ground sampling distance (m per pixel) looking straight down from height h."""
    return h * pitch / f


def ifov(pitch=TH_PITCH, f=TH_F):
    """Instantaneous field of view of one pixel, rad."""
    return pitch / f


def fov(n_px, pitch=TH_PITCH, f=TH_F):
    """Full field of view (rad) across n_px pixels."""
    return 2 * math.atan(n_px * pitch / 2 / f)


def footprint(h, n_px, pitch=TH_PITCH, f=TH_F):
    """Ground width (m) seen across n_px pixels from height h (flat ground, nadir)."""
    return 2 * h * math.tan(fov(n_px, pitch, f) / 2)


def vis_gsd(h):
    """The visible camera's GSD (m per pixel) at height h."""
    return h / VIS_FPX


def max_height_for_gsd(gsd_m, pitch=TH_PITCH, f=TH_F):
    return gsd_m * f / pitch


if __name__ == "__main__":
    print(f"thermal: IFOV {ifov()*1e3:.3f} mrad, FOV {math.degrees(fov(TH_W)):.1f} x "
          f"{math.degrees(fov(TH_H)):.1f} deg, GSD at 25 m {gsd(25)*100:.2f} cm, footprint "
          f"{footprint(25, TH_W):.1f} x {footprint(25, TH_H):.1f} m")
    print(f"IEC 3 cm/px -> fly at most {max_height_for_gsd(0.03):.1f} m")
    print(f"visible: f {VIS_FPX:.0f} px, GSD at 25 m {vis_gsd(25)*100:.2f} cm, footprint "
          f"{VIS_W*vis_gsd(25):.1f} x {VIS_H*vis_gsd(25):.1f} m")

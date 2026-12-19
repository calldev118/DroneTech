# Chapter 35: facts checked on the web and in the ArduPilot source

Quotes are copied from the pages named; anything not found is marked ASSUMED in the
labs and the chapter.

## Hubble's mirror (the opener)

- NASA, "Hubble's Mirror Flaw", https://science.nasa.gov/mission/hubble/overview/hubbles-mirror-flaw/
  - Launched 24 April 1990; NASA announced on 27 June 1990 that the mirror was flawed
    (spherical aberration).
  - "It was too flat near its outer edge. The error was 10 times larger than the specified
    tolerance…"
  - "The spacing was off by 1.3 millimeters, which resulted in a mirror that was too flat away
    from its center."
  - "Astronauts installed both WFPC2 and COSTAR during Hubble's first servicing mission in
    December 1993."
- NASA Hubble timeline: "The curvature of the mirror was off by 2 microns, or 1/50th the width
  of a human hair…"; Servicing Mission 1, December 2–13, 1993, STS-61, Endeavour.
  (A figure of 2.2 µm seen elsewhere was not verified; the book uses NASA's 2 µm.)
- The Hubble Space Telescope Optical Systems Failure Report (Lew Allen, chairman), NASA
  NTRS 19910003124, https://ntrs.nasa.gov/citations/19910003124
  - The mirror is "too much flattened away from the mirror's center (a 0.4-wave rms
    wavefront error at 632.8 nm)"; the error is "ten times larger than the specified tolerance".
  - The reflective null corrector "consisted of two small mirrors and a lens"; its field
    lens was out of place: "the measured amount, 1.3 mm, accounts in detail" for the error.
  - The operator's laser measurement reflected from the field cap, where its non-reflecting
    coating had broken away, instead of the end of the metering rod; spacers were added; the
    adjustment was not staked.
  - "No verification of the reflective null corrector's dimensions was carried out…"
  - The inverse null corrector "clearly showed the error"; the refractive null corrector
    "too, clearly showed the error"; "Both indicators of error were discounted at the time
    as being themselves flawed."
  - "Reliance on a single test method was a process which was clearly vulnerable to simple
    error"; the project worked under "great concern about cost and schedule".
- Photograph: "Hubble Images of M100 Before and After Mirror Repair" (NASA, public domain),
  Wikimedia Commons.

## SIYI ZT6 (the payload chosen for RD-2)

SIYI product, specification and FAQ pages (read December 2026):
https://siyi.biz/en/product/tri-axis-multi-sensor-gimbal-pod/zt6/ , .../zt6/spec/ and
.../zt6/faq/

- Thermal: uncooled VOx, 640 × 512; lens 13 mm F1.0, fixed focus (one paragraph of the
  product page says 19 mm; the specification table says 13 mm: the book uses 13 mm and
  notes the conflict); 8–14 µm; FOV in the FAQ "31.9° × 25.7°"; 30 fps; NETD "50mK";
  high gain −20 to +150 °C ±2 °C; low gain 50 to 550 °C ±5 °C; "Thermometric" (the word
  radiometric is not used); 2× digital zoom.
- Visible: Sony 1/2.7″ CMOS (the product page says 1/2.8″); 8 MP; 4K 3840 × 2160 at 30 fps;
  "Focal Length: 20 mm" (probably the 35 mm-equivalent; not stated); F2.8; DFOV 93°,
  HFOV 84.5°; 6× digital zoom.
- Gimbal: 3-axis; pitch −90° to +25°, yaw ±270°, roll ±45°; "Angular Vibration Range ±0.01°".
- 177 g, 197 g with the anti-vibration board; 73.5 × 75 × 131.5 mm (which axis is the
  height is not stated: ASSUMED 131.5 mm); 11–25.2 V; average 6.5 W, "Summit" 15 W; IP53;
  −10 to 50 °C.
- Video out over Ethernet (and CVBS, micro-HDMI); control by S.Bus, UART, Ethernet UDP/TCP;
  recording "15 Mbps (H.265 Codec)", MP4/JPG, microSD up to 256 GB.
- "Compatible with ArduPilot & PX4 (Mavlink)"; SIYI SDK.
- Not stated anywhere: pixel pitch (12 µm ASSUMED, consistent with 13 mm and the FOV: Lab
  35.1 gives 32.9° × 26.6°), RTSP, H.264, bolometer time constant (10 ms ASSUMED).

## IEC TS 62446-3:2017 (thermography of PV plants)

Free preview of IEC TS 62446-3:2017 (Table 1, Table 2 and clauses shown in the sample):
https://cdn.standards.iteh.ai/samples/22683/4de66fa53f2c4b8591ebe1672331acb4/IEC-TS-62446-3-2017.pdf

- Table 1: spectral range 2–5 µm or 8–14 µm (2–5 µm only for back-of-module work, glass
  being transparent near 3 µm); object range −20 to +120 °C; ambient −10 to +40 °C;
  "NETD ≤ 0,1 K at 30 °C"; geometric resolution "PV module: max. 3 cm of the module edge per
  pixel" (footnote: "3 cm length of edge per pixel equals 5 x 5 pixel on a 6" PV cell");
  "real measuring spot mostly is defined as 3 x 3 pixel"; absolute error "<±2K";
  adjustable emissivity and reflected temperature; calibration at least every two years;
  radiometric information stored.
- IR camera of at least 320 × 240 recommended; the photo camera "typically at least 30 times
  higher" in resolution: "For an IR camera of 640 x 480 pixel a separate photo camera with at
  least 9 Mpix is suitable".
- Table 2: irradiance sensor ±5 %, ambient temperature ±2 K, wind (Beaufort), cloud (okta),
  soiling, current ±2 %.
- Inspection every four years recommended; a second person present; "Collecting IR images can
  be done … by hand or drones. Care shall be taken that the method selected still meets the
  resolution requirements"; all equipment synchronised in date and time.
- IEA PVPS slides (S. Spataru, DTU, 2025),
  https://iea-pvps.org/wp-content/uploads/2025/08/07_S.-Spataru_Framing-Drone-IRT-Conditions.pdf : "> 600 W/m2", "Windspeed < 28 km/h", "Low cloud
  coverage", "Spatial resolution max. 3 cm/pixel"; about 3 cm/px at 14 m with their camera.

## Livox Mid-360 (the LiDAR compared)

https://www.livoxtech.com/mid-360/specs: 905 nm; 40 m at 10 % reflectivity, 70 m at 80 %
(100 klx); FOV 360° × −7° to 52°; 200,000 points/s; 10 Hz; range precision ≤ 2 cm at 10 m;
angular precision < 0.15°; 265 g; 6.5 W; 9–27 V; Class 1 laser; IMU ICM40609; IP67;
65 × 65 × 60 mm; Ethernet; PTPv2 and GPS time sync.

## Namo Drone Didi (agricultural spraying in India)

Press Information Bureau: https://pib.gov.in/PressReleasePage.aspx?PRID=1980681 and later
releases.

- Cabinet approval on 29 November 2023: Rs 1,261 crore; 15,000 drones for women's self-help
  groups; 80 % of the cost, up to Rs 8 lakh, paid by the scheme; for spraying liquid
  fertilisers and pesticides; 15 days of training (pilot and assistant).
- Period 2024-25 to 2025-26 in the approval; a release of 24 March 2026 gives 2023-24 to
  2025-26 (conflict noted).
- 500 drones distributed by lead fertiliser companies in 2023-24.
- Not found: DJI Agras T16 specification page (script-only), MicaSense specifications
  (refused automated access). Sprayer flows and swaths in the labs are ASSUMED.

## Sentinel-2 (Lab 35.5)

- Earth Search STAC (Element 84), collection sentinel-2-l2a, items S2C_43REQ_20250302_0_L2A
  (cloud 0.005 %) and S2C_43REQ_20250521_0_L2A (0.001 %):
  https://earth-search.aws.element84.com/v1/collections/sentinel-2-l2a/items/S2C_43REQ_20250302_0_L2A
- The item says `s2:processing_baseline` 05.11, `earthsearch:boa_offset_applied` false, and
  for each band `scale` 0.0001 and `offset` −0.1. The Cloud-Optimised GeoTIFF itself has
  offset 0 and scale 1. With the −0.1 offset, 98 % of blue pixels and 76 % of red pixels on
  2 March would be negative (impossible), so Lab 35.5 uses reflectance = DN / 10,000.
- Credit: contains modified Copernicus Sentinel data 2025.

## ArduPilot 4.7.3 source (tools/sitl/ardupilot)

- AP_Camera: `CAM_MAX_ROLL` postpones distance triggering above the roll limit;
  `CAM_AUTO_ONLY` restricts it to AUTO; the distance check runs in `AP_Camera::update` at
  50 Hz (ArduCopter scheduler); a picture is taken when the AHRS position is at least
  `TRIGG_DIST` from the last one. CAM1_TYPE values 0 None, 1 Servo, 2 Relay, 3 GoPro in Solo
  gimbal, 4 Mount (Siyi, Topotek, Viewpro, Xacti), 5 MAVLink, 6 MAVLinkCamV2, 7 Scripting,
  8 RunCam. SERVOn_FUNCTION 10 = camera trigger.
- AP_Mount: MNT1_TYPE 8 = Siyi; Siyi hardware model ('8','3') is "ZT6"; the driver asks the
  ZT6 and ZT30 for the thermal minimum and maximum; ZT6 has 6× digital zoom in the driver;
  SERIALn_PROTOCOL 8 = Gimbal. Mount limits MNT1_PITCH_MIN/MAX, _ROLL_MIN/MAX, _YAW_MIN/MAX
  (defaults −90/20, −30/30, −180/180); default mode MNT1_DEFLT_MODE (3 = RC targeting).
- AC_Sprayer: pump command = ground speed (cm/s) × SPRAY_PUMP_RATE (% per m/s, default 10),
  at least 100 × SPRAY_PUMP_MIN (default 0), at most 10,000 (full); starts 100 ms after the
  speed exceeds SPRAY_SPEED_MIN (default 100 cm/s), stops 1,000 ms after it falls below;
  spinner PWM SPRAY_SPINNER (default 1300); runs at 3 Hz in ArduCopter's scheduler.
  SERVOn_FUNCTION 22 = sprayer pump, 23 = sprayer spinner; 28 = gripper; 88 = winch;
  6/7/8 = mount yaw/pitch/roll. MAV_CMD_DO_SPRAYER param 1 = 1 on, 0 off. ZigZag mode can
  run the sprayer automatically (ZIGZ_SPRAYER 1).

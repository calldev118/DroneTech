# Facts from the web used in Chapter 33 (checked 18 Dec 2026)

Short quotes, with where they came from. Anything not listed here and not
measured in the labs is marked ASSUMED in the text.

## A. The Monviso search (story)
Sources: explorersweb.com "AI Solves the Mystery of Missing Italian Climber"
(7 Aug 2025, citing WIRED Italy); advnture.com (29 Aug 2025); thenews.com.pk
reprint of a BBC story "A red pixel in the snow" (9 Jan 2026).
- Climber Nicola Ivaldo, "an orthopedic surgeon from Liguria" (EW). Age differs
  (64 in EW and AD, 66 in the BBC reprint): not used.
- Monviso, 3,841 m (EW, AD). Solo climb "On September 14, 2024" (EW).
- Search from "September 17, when helicopters, drones, and canine units scoured
  the north and west faces"; "By October 9 ... the search was called off" (EW).
- July 2025: CNSAS (National Alpine and Speleological Rescue Corps) returned;
  phone data narrowed the search to "183 hectares on the dangerous North Face" (BBC).
- "2,600 images in just five hours" on 29 July (EW); "2,600 high-resolution
  images" (BBC). The BBC reprint says "two drones"; only it gives a number.
- Software "enhanced ... over the past year and a half to recognize colors and
  shapes"; it "analyzed these many images in a single afternoon" (EW). Checking
  them by eye "could have taken humans months" (BBC).
- It flagged "a tiny, anomalous cluster of bright red pixels against the grey
  rock and white snow" (BBC): Ivaldo's helmet. "By July 31, the team confirmed the
  find at 3,150m in the steep and narrow Perotti Canal" (EW). Helicopter recovery
  "within three days, despite fog and bad weather" (EW).
- A rescuer (unnamed): "The future challenge will be to incorporate these complex
  analyses directly on the board of the drones and during the SAR flight." (BBC)

## B. Edge AI hardware
- Raspberry Pi AI Kit (Hailo-8L, 13 TOPS), summer 2024. AI HAT+ Oct 2024: 13 TOPS
  (Hailo-8L) $70 and 26 TOPS (Hailo-8) $110 (raspberrypi.com news, Tom's Hardware).
- AI HAT+ 2, 15 Jan 2026: Hailo-10H, "40 TOPS (INT4)", about 20 TOPS at INT8,
  8 GB on-board RAM, $130 at launch (raspberrypi.com, The Register, heise).
- NVIDIA Jetson Orin Nano Super Developer Kit, Dec 2024: 67 TOPS (sparse INT8 in
  NVIDIA's table), $249, down from $499; the older kit gets it by a software
  update (NVIDIA developer blog, Tom's Hardware).

## C. Papers (arXiv abstract pages)
- YOLO, Redmon et al. (1506.02640): base model "45 frames per second", Fast YOLO
  "155 frames per second".
- COCO, Lin et al. (1405.0312): "2.5 million labeled instances in 328k images",
  "91 objects types".
- ResNet, He et al. (1512.03385): "up to 152 layers", "3.57% error on the
  ImageNet test set", "won the 1st place on the ILSVRC 2015 classification task".
- MobileNetV3, Howard et al., ICCV 2019 (1905.02244): Large and Small.
- Faster R-CNN, Ren et al. (1506.01497): RPN "shares full-image convolutional
  features with the detection network"; "5fps ... on a GPU".
- SSD, Liu et al., ECCV 2016 (1512.02325): "72.1% mAP on VOC2007 test at 58 FPS".
- U-Net, Ronneberger et al., MICCAI 2015 (1505.04597): "trained end-to-end from
  very few images".
- Segment Anything, Kirillov et al. (2304.02643): "1B masks and 11M images".
- SORT, Bewley et al., ICIP 2016 (1602.00763): "the Kalman Filter and Hungarian
  algorithm", "updates at a rate of 260 Hz".
- ByteTrack, Zhang et al. (2110.06864): "associating almost every detection box
  instead of only the high score ones".
- Focal loss / RetinaNet, Lin et al. (1708.02002): "extreme foreground-background
  class imbalance".
- Datasheets for Datasets, Gebru et al., CACM Dec 2021 (1803.09010).
- Model Cards for Model Reporting, Mitchell et al., FAT* 2019 (1810.03993).
- Integer-only inference, Jacob et al. (1712.05877).
- VisDrone, Zhu et al., "Detection and Tracking Meet Drones Challenge", TPAMI
  (2001.06303): "14 different cities across China".

## D. Standards
- IEC TS 62446-3:2017, outdoor infrared thermography of PV modules and plants:
  sets equipment, conditions, procedure, report, personnel and "a matrix for
  thermal abnormalities" (IEC webstore and preview). Its thresholds are in the
  paid text: not used.

## Not found, not used
- The Monviso software's author, flight height, and how many spots it flagged.
- IEC TS 62446-3 temperature thresholds.

## E. Law (responsible AI)
- India: Digital Personal Data Protection Act, 2023; the DPDP Rules, 2025 were
  notified on 13 November 2025 (PIB backgrounder of 14 November) with "an eighteen-month period for phased
  compliance" (PIB backgrounder, pib.gov.in PRID 2190655).

## F. YOLO code (GitHub, read 18 Dec 2026)
- YOLOv5 utils/loss.py, build_targets: `g = 0.5  # bias`; offsets [0, 0], [1, 0],
  [0, 1], [-1, 0], [0, -1]; `j, k = ((gxy % 1 < g) & (gxy > 1)).T`: the centre cell
  plus at most one horizontal and one vertical neighbour, the ones nearer the
  box centre. Decoding: `pxy = pxy.sigmoid() * 2 - 0.5`,
  `pwh = (pwh.sigmoid() * 2) ** 2 * anchors[i]`.
- github.com/ultralytics/ultralytics: LICENSE is the GNU AGPL v3; the README
  offers an "Ultralytics Enterprise License" for "development and production
  use" "bypassing the open-source requirements of AGPL-3.0".
- YOLO26: shown by Ultralytics at YOLO Vision 2025 (London, September 2025;
  arXiv 2509.25164 says "released in September 2025"); launch press release
  dated 14 January 2026 (Business Wire). Five sizes n, s, m, l, x.

## G. Arm dot-product instructions (checked 18 Dec 2026)
- SDOT/UDOT: optional in Armv8.2-A, mandatory from Armv8.4-A (Arm architecture
  notes; Arm developer blog "Exploring the Arm dot product instructions").
- Cortex-A76 (the Raspberry Pi 5's core): Wikipedia lists dot-product support; not
  confirmed in Arm's Cortex-A76 manual here, so the book marks it ASSUMED. On the
  Pi, `lscpu` (or /proc/cpuinfo) shows the flag `asimddp` if present.

## H. Raspberry Pi temperature and throttling (read 19 Dec 2026)
Source: Raspberry Pi's documentation, "Frequency management and thermal control",
github.com/raspberrypi/documentation, file
documentation/asciidoc/computers/raspberry-pi/frequency-management.adoc (the
raspberrypi.com page itself refused the automated request).
- "When the core temperature is between 80°C and 85°C, the Arm cores will be
  progressively throttled back. If the temperature reaches 85°C, both the Arm cores
  and the GPU will be throttled back."
- "the `vcgencmd` command provides an accurate and instantaneous reading of the
  current SoC temperature": `vcgencmd measure_temp`.
Used in Lab 33.5’s hardware step.

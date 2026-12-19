Web sources for Chapter 30, checked 17 December 2026. Each fact has its URL and the
words of the page (quoted), so the book's claims can be checked again.

# Fact-check research: "Linux, ROS 2 and Companion Computers"

Fetched 2026-12-17. Every quote below is copied from a page fetched in this session.
How each page was read:
- (curl) means the HTML was downloaded and turned into plain text locally, so the quote is exact.
- (PDF) means a PDF was fetched and its text extracted with pdftotext, so the quote is exact.
- (WebFetch) means the site blocked plain download (Cloudflare or Intel). The quote came back through the WebFetch extractor and is very likely exact, but it was not checked character by character.
- (GitHub source) means docs.ros.org blocked automated access with an Anubis bot check. The quote is from the reStructuredText source of the same page in the official `ros2/ros2_documentation` repo, rolling branch at commit 6c95872 unless another branch is named.

---

## A. Ingenuity Flight 6 anomaly (22 May 2021)

Source (curl): https://science.nasa.gov/blog/surviving-an-in-flight-anomaly-what-happened-on-ingenuitys-sixth-flight/
Page header: "Surviving an In-Flight Anomaly: What Happened on Ingenuity's Sixth Flight", "May 27, 2021". Byline at the end: "Written by Håvard Grip, Ingenuity Mars Helicopter Chief Pilot at NASA's Jet Propulsion Laboratory". The header byline reads "NASA Science Editorial Team".

| Fact | Verbatim quote |
|---|---|
| Date of flight: 22 May 2021, sol 91 | "This image of Mars was taken from the height of 33 feet (10 meters) by NASA's Ingenuity Mars helicopter during its sixth flight on May 22, 2021." / "On the 91st Martian day, or sol, of NASA's Mars 2020 Perseverance rover mission, the Ingenuity Mars Helicopter performed its sixth flight." |
| Flight plan: 10 m altitude, 150 m SW at 4 m/s, 15 m S, 50 m NE | "Ingenuity was commanded to climb to an altitude of 33 feet (10 meters) before translating 492 feet (150 meters) to the southwest at a ground speed of 9 mph (4 meters per second). At that point, it was to translate 49 feet (15 meters) to the south while taking images toward the west, then fly another 164 feet (50 meters) northeast and land." |
| The glitch: about 54 s in, one image lost, then every later timestamp wrong | "Approximately 54 seconds into the flight, a glitch occurred in the pipeline of images being delivered by the navigation camera. This glitch caused a single image to be lost, but more importantly, it resulted in all later navigation images being delivered with inaccurate timestamps." |
| Mechanism: "phantom errors" | "The resulting inconsistencies significantly degraded the information used to fly the helicopter, leading to estimates being constantly "corrected" to account for phantom errors. Large oscillations ensued." |
| Effect: oscillation, more than 20° roll/pitch, power spikes | "Prior to landing safely, onboard sensors indicated the rotorcraft encountered roll and pitch excursions of more than 20 degrees, large control inputs, and spikes in power consumption." |
| When it started | "Telemetry from Flight Six shows that the first 150-meter leg of the flight went off without a hitch. But toward the end of that leg, something happened: Ingenuity began adjusting its velocity and tilting back and forth in an oscillating pattern." |
| Landing: within about 5 m of target | "Despite encountering this anomaly, Ingenuity was able to maintain flight and land safely on the surface within approximately 16 feet (5 meters) of the intended landing location." |
| Design feature 1: stability margin | "We designed Ingenuity to tolerate significant errors without becoming unstable, including errors in timing. This built-in margin was not fully needed in Ingenuity's previous flights, because the vehicle's behavior was in-family with our expectations, but this margin came to the rescue in Flight Six." |
| Design feature 2: navcam images ignored in the final descent | "we stop using navigation camera images during the final phase of the descent to landing to ensure smooth and continuous estimates of the helicopter motion during this critical phase. That design decision also paid off during Flight Six: Ingenuity ignored the camera images in the final moments of flight, stopped oscillating, leveled its attitude, and touched down at the speed as designed." |
| Robustness quote | "In a very real sense, Ingenuity muscled through the situation, and while the flight uncovered a timing vulnerability that will now have to be addressed, it also confirmed the robustness of the system in multiple ways." |
| Subsystems that absorbed the extra demand | "Flight Six ended with Ingenuity safely on the ground because a number of subsystems – the rotor system, the actuators, and the power system – responded to increased demands to keep the helicopter flying." |
| Control rate: 500 times per second | "The onboard control system reacts to the estimated motions by adjusting control inputs rapidly (at a rate of 500 times per second)." |
| Navcam rate in flight: 30 images per second | "For the majority of time airborne, the downward-looking navcams takes 30 pictures a second of the Martian surface and immediately feeds them into the helicopter's navigation system." |
| Navigation uses IMU plus camera, with each image timestamped | "First, it examines the timestamp that it receives together with the image in order to determine when the image was taken." |

---

## B. Ingenuity computer architecture

### B1. JPL design paper (AIAA SciTech 2018, DOI 10.2514/6.2018-0023), hosted on NASA Ames
Source (PDF): https://rotorcraft.arc.nasa.gov/Publications/files/Balaram_AIAA2018_0023.pdf
Title: "Mars Helicopter Technology Demonstrator", J. (Bob) Balaram, Timothy Canham, … Håvard Fjær Grip, … (JPL/NASA Ames). Caution: this is a 2018 design paper, and it calls the parts "A set of candidate parts".

| Fact | Verbatim quote |
|---|---|
| Three-level fault-tolerant computing; flight software is F Prime (F') | "A three-level fault-tolerant computing architecture is used on the helicopter as shown in Fig. 9. Software is implemented using the F' software framework [10]." |
| Navigation/high-level processor: Snapdragon 801, Linux, 2.26 GHz quad-core, 2 GB RAM, 32 GB flash | "The Snapdragon™ processor from Intrinsyc® with a Linux operating system performs high-level functions on the helicopter. The Snapdragon™ processor has a 2.26 GHz Quad-core Snapdragon™ 801 processor with 2 GB Random Access Memory (RAM), 32 GB Flash memory, …" |
| What the Snapdragon does | "This processor implements visual navigation via a velocity estimate derived from features tracked in the VGA camera, filter propagation for use in flight control, data management, command processing, telemetry generation, and radio communication." |
| Two redundant flight-control MCUs (hot spare) | "The Snapdragon™ processor is connected to two flight-control (FC) Microcontroller Units (MCU) via a Universal Asynchronous Receiver/Transmitter (UART). These MCU processor units operate redundantly … At any given time, one of the MCU is active with the other waiting to be hot-swapped in case of a fault." |
| MCU part: TI TMS570LC43x, 300 MHz | "The MCU from Texas Instruments is a TMS570LC43x high-reliability automotive processor operating at 300 MHz, with 512 K RAM, 4 MB flash memory, UART, SPI, GPIO." |
| TI Hercules, lockstep Cortex-R5F | "The two redundant TI Hercules safety processors serve as the low-level flight controller (FC); each has dual-core lockstep ARM Cortex-R5F and ECC protected Flash and RAM." |
| FPGA: Microsemi ProASIC3L, military grade | "The FPGA device is a military-grade version of MicroSemi's ProASIC3L, which uses the same silicon as the radiation-tolerant device from the same family." |
| FPGA hot-swaps the MCU on a fault | "If a fault is detected, it signals the error to the FPGA; the FPGA switches to the other processor and power cycles the faulty one, so the flight control software continues to run without disruption." |
| Control-loop rate: 500 Hz attitude loop | "The FPGA performs vehicle flight control including an attitude control loop operating at 500 Hz, an outer motor control loop, waypoint guidance, sensor I/O from the IMU, altimeter and inclinometer, and analog telemetry for current and temperature sensing." |
| Navigation camera (design-stage figure: 10 fps) | "Navigation (NAV) Camera. This is a global-shutter, nadir pointed grayscale 640 by 480 pixel sensor (Omnivision OV7251) … and is capable of acquiring images at 10 frames/sec." **Conflict:** the 2021 Flight 6 blog (section A) says "30 pictures a second" for actual flights. Use 30 per second for flight operations and attribute it to the 2021 blog. |
| Sensors | "IMU. These are two 3-axis MEMS device from Bosch (Sensortec BMI-160)" / "Altimeter. This is a time-of-flight altimeter with a range of 10's of meters from Garmin (Lidar-Lite-V3)." |

### B2. F Prime official site, project list
Source (curl): https://fprime.jpl.nasa.gov/overview/projects/
The Ingenuity entry reads: "Mars Helicopter (Ingenuity) | Type: Airborne | NASA Center / Company: NASA JPL | OS: Linux | HW Platform: Qualcomm's Snapdragon 801 | Start Date: Jul. 30, 2020". The page still shows "End Date: Ongoing", which is stale.
Also: https://raw.githubusercontent.com/nasa/fprime/devel/README.md: "F´ (F Prime) is a component-driven framework that enables rapid development and deployment of spaceflight and other embedded software applications. Originally developed at the Jet Propulsion Laboratory, F´ has been successfully deployed on several space applications."

### B3. Final flight count and end of mission
Source (curl): https://www.jpl.nasa.gov/news/after-three-years-on-mars-nasas-ingenuity-helicopter-mission-ends/ (dated "Jan. 25, 2024")
- "Originally designed as a technology demonstration to perform up to five experimental test flights over 30 days, the first aircraft on another world operated from the Martian surface for almost three years, performed 72 flights, and flew more than 14 times farther than planned while logging more than two hours of total flight time."
- "NASA's Ingenuity Mars Helicopter flew for the last time on Jan. 18, 2024. NASA announced the end of mission for Ingenuity on Jan. 25, 2024."
- Cause: "The smooth, relatively featureless terrain proved difficult for the helicopter's navigation system to track during Flight 72, on Jan. 18, 2024, resulting in a rough landing."
- "imagery of its Jan. 18 flight sent to Earth this week indicates one or more of its rotor blades sustained damage during landing and it is no longer capable of flight."
- First flight: "achieving the first powered, controlled flight on another planet on April 19, 2021."
- Qualcomm's role: "AeroVironment Inc., Qualcomm, and SolAero also provided design assistance and major vehicle components."
- Winter resets: "Ingenuity was unable to power its heaters throughout the night during the coldest parts of winter, resulting in the flight computer periodically freezing and resetting."

Also checked: https://www.jpl.nasa.gov/news/press_kits/ingenuity/landing/mission/spacecraft (curl). That page gives cameras only, with no processor details: "One black-and-white 0.5 megapixel downward-facing navigation camera on the bottom of the fuselage." / "One color 13 megapixel horizon-facing terrain camera …"

---

## C. Companion-computer boards

### C1. Raspberry Pi 5
a) Product page (WebFetch; Cloudflare blocked curl): https://www.raspberrypi.com/products/raspberry-pi-5/
- CPU: "Broadcom BCM2712 2.4GHz quad-core 64-bit Arm Cortex-A76 CPU"
- RAM: "LPDDR4X-4267 SDRAM (1GB, 2GB, 4GB, 8GB, and 16GB)"
- Power: "5V/5A DC power via USB-C, with Power Delivery support"
- No prices are shown on the product page.

b) Official product brief (PDF, "Published November 2026"): https://pip-assets.raspberrypi.com/categories/892-raspberry-pi-5/documents/RP-008348-DS-10-raspberry-pi-5-product-brief.pdf (reached from https://datasheets.raspberrypi.com/rpi5/raspberry-pi-5-product-brief.pdf, which redirects)
- "Featuring a 64-bit quad-core Arm Cortex-A76 processor running at 2.4GHz, Raspberry Pi 5 delivers a 2 to 3× increase in CPU performance relative to Raspberry Pi 4."
- "Processor Broadcom BCM2712 2.4GHz quad-core 64-bit Arm Cortex-A76 CPU"
- "LPDDR4X-4267 SDRAM (options for 1GB, 2GB, 4GB, 8GB and 16GB)"
- "5V/5A DC power via USB-C, with Power Delivery support"
- "Raspberry Pi 5 will remain in production until at least January 2036"
- **Current list prices (Nov 2026 brief):** "List price 1GB $45 / 2GB $77.50 / 4GB $110 / 8GB $175 / 16GB $385"

c) Launch announcement (WebFetch; Cloudflare): https://www.raspberrypi.com/news/introducing-raspberry-pi-5/
- **Launch prices:** "Priced at $60 for the 4GB variant" and "$80 for its 8GB sibling (plus your local taxes)". Availability: "coming at the end of October".
- Performance: "we have between two and three times the CPU and GPU performance"
- **Power:** "peak power consumption increases to around 12W, versus 8W for Raspberry Pi 4"; it "supports a 5V, 5A (25W) operating mode" with the "27W USB-C Power Supply".
- Date: the extractor found no date in the article body, and the earliest comment is dated 28 September 2023. "Announced 28 Sep 2023, shipping end of Oct 2023" is therefore strongly indicated but the exact announcement day is inferred.

d) Official documentation source (GitHub raw, raspberrypi/documentation master): https://raw.githubusercontent.com/raspberrypi/documentation/master/documentation/asciidoc/computers/raspberry-pi/power-supplies.adoc (rendered at raspberrypi.com/documentation/computers/raspberry-pi.html)
- "For Raspberry Pi 5, we recommend the 27 W USB-C Power Supply."
- Table row for Raspberry Pi 5: recommended PSU current "5.0A", maximum total USB peripheral current "1.6A (600mA if using a 3A power supply)", **typical bare-board active current "800mA"**.
- "Raspberry Pi 5 provides 1.6 A of power to downstream USB peripherals when connected to a power supply capable of 5 A at +5 V (25 W). When connected to any other compatible power supply, Raspberry Pi 5 restricts downstream USB devices to 600 mA of power."
- "By default, the Raspberry Pi 5 consumes around 1 W to 1.4 W of power when turned off."

### C2. NVIDIA Jetson Orin Nano Super Developer Kit
a) Product page (curl): https://www.nvidia.com/en-us/autonomous-machines/embedded-systems/jetson-orin/nano-super-developer-kit/
- "It delivers up to 67 TOPS of AI performance—a 1.7X improvement over its predecessor"
- Spec table: "AI Performance | 67 INT8 TOPS"; "GPU | NVIDIA Ampere architecture with 1024 CUDA cores and 32 tensor cores"; "CPU | 6-core Arm® Cortex®-A78AE v8.2 64-bit CPU 1.5MB L2 + 4MB L3"; "Memory | 8GB 128-bit LPDDR5 102 GB/s"; "Power | 7W–25W"
- "CPU Frequency 1.7 GHz" (footnote: "Up from 1.5GHz").
- No price on this page.

b) NVIDIA Technical Blog, Dec 17, 2024 (curl): https://developer.nvidia.com/blog/nvidia-jetson-orin-nano-developer-kit-gets-a-super-boost/
- **Price:** "New reduced price of $249, down from $499."
- "…67 Sparse TOPs, 102 GB/s memory bandwidth, and a 1.7 GHz CPU clock speed at a reduced price of $249."
- **Power modes** (table "MODULE POWER"): original kit "7W | 15W", Super kit "7W | 15W | 25W".
- **TOPS caveat:** the table lists "67 TOPS (Sparse) 33 TOPS (Dense) 17 FP16 TFLOPs" against the original kit's "40 INT8 TOPS (Sparse) 20 INT8 TOPS (Dense)". The 67 TOPS headline is a sparse INT8 figure.
- GPU clock "1,020 MHz" for Super, "635 MHz" for the original.
- "Mode 2 is MAXN mode, which brings the super performance. sudo nvpmodel -m 2"
- Same hardware: "With the same hardware architecture, this performance boost is enabled by a new power mode which increases the GPU, memory, and CPU clocks."

### C3. NVIDIA Jetson Orin NX
Source (curl): https://www.nvidia.com/en-us/autonomous-machines/embedded-systems/jetson-orin/
- Comparison table (current "Super" figures): AI performance "Jetson Orin NX 16GB … 157 TOPS" and "Jetson Orin NX 8GB … 117 TOPS"; Power "10W - 15W - 25W - 40W" for both NX modules. CPU "8-core Arm® Cortex®-A78AE v8.2 64-bit CPU 2MB L2 + 4MB L3" for NX 16GB; GPU "1024-core NVIDIA Ampere architecture GPU with 32 Tensor Cores"; GPU max frequency "1173MHz".
- **Inconsistency on the same page.** The prose paragraph still reads: "Jetson Orin NX modules deliver up to 100 TOPS of AI performance in the smallest Jetson form factor, with power configurable between 10W and 25W." That is the pre-Super figure; the table gives the Super-mode figures. State which one you use.
- Family: "The Jetson Orin™ family includes seven modules with identical architecture, offering up to 275 trillion operations per second (TOPS)".
- Orin Nano modules in the same table: "7W - 15W - 25W" (Nano 8GB), "7W - 10W - 25W" (Nano 4GB, as printed).

### C4. Rockchip RK3588
Source (curl): https://www.rock-chips.com/a/en/products/RK35_Series/2022/0926/1660.html
- "8nm process, quad-core Cortex-A76 + quad-core Cortex-A55"
- "6.0 TOPs NPU， enable various AI applications"
- Spec table: "CPU • Quad core Cortex-A76 + Quad-core Cortex-A55"; "NPU • 6TOPS NPU ，triple core, support int4/int8/int16/FP16/BF16/TF32 acceleration"; "GPU • ARM Mali-G610 MC4"; "Android and Linux OS".
- CPU clock speed: not on this page.

### C5. Intel Processor N100
Source (WebFetch; Intel blocks curl): https://www.intel.com/content/www/us/en/products/sku/231803/intel-processor-n100-6m-cache-up-to-3-40-ghz/specifications.html
- "Total Cores | 4", "Total Threads | 4", "Max Turbo Frequency | 3.40 GHz", "TDP | 6 W", "Launch Date | Q1'23", "Lithography | Intel 7", "Max Memory Size (dependent on memory type) | 16 GB", "Memory Types | DDR4 3200 MT/s DDR5 4800 MT/s LPDDR5 4800 MT/s", "Code Name | Products formerly Alder Lake-N".

---

## D. ROS 2 distributions (docs.ros.org Releases page)

Rendered page: https://docs.ros.org/en/rolling/Releases.html. It returned an Anubis "Making sure you're not a bot!" page to both curl and WebFetch.
Source used (GitHub source of that page): https://raw.githubusercontent.com/ros2/ros2_documentation/rolling/source/Releases.rst

Table rows (Distro / Release date / EOL date):
- "Lyrical Luth — May 22, 2026 — May 2031"
- "Kilted Kaiju — May 23, 2025 — November 30, 2026" (**already EOL** as of 17 Dec 2026)
- "Jazzy Jalisco — May 23, 2024 — May 2029"
- "Iron Irwini — May 23, 2023 — December 4, 2024"
- "Humble Hawksbill — May 23, 2022 — May 2027"
- Future: "Makoa Mata-mata — May 2027 — Dec 2028"
- "Rows in the table marked in blue are the currently supported distributions."

Rolling:
- "ROS 2 Rolling Ridley is the rolling development distribution of ROS 2. It is described in REP 2002 and was first introduced in June 2020."
- "As the name implies, Rolling is continuously updated and **can have in-place updates that include breaking changes**. We recommend that most people use the most recent stable distribution instead"

New LTS: https://raw.githubusercontent.com/ros2/ros2_documentation/rolling/source/Releases/Release-Lyrical-Luth.rst says "*Lyrical Luth* is the twelfth release of ROS 2. It is a Long Term Support (LTS) release, and it is supported until May 2031."
Platforms (Release-Humble-Hawksbill.rst and Release-Jazzy-Jalisco.rst, same folder): Humble Tier 1 is "Ubuntu 22.04 (Jammy): amd64 and arm64"; Jazzy Tier 1 is "Ubuntu 24.04 (Noble): amd64 and arm64".

### ROS_AUTOMATIC_DISCOVERY_RANGE
a) Jazzy tutorial source: https://raw.githubusercontent.com/ros2/ros2_documentation/jazzy/source/Tutorials/Advanced/Improved-Dynamic-Discovery.rst (rendered: https://docs.ros.org/en/jazzy/Tutorials/Advanced/Improved-Dynamic-Discovery.html)
- "ROS_AUTOMATIC_DISCOVERY_RANGE: controls how far ROS nodes will try to discover each other."
- "SUBNET is the default, and for DDS based middleware it means it will discover any node reachable via multicast." / "LOCALHOST means a node will only try to discover other nodes on the same machine." / "OFF means the node won't discover any other nodes, even on the same machine." / "SYSTEM_DEFAULT means "don't change any discovery settings"."
- "ROS_STATIC_PEERS: is a semicolon (;) separated list of addresses that ROS should try to discover nodes on."
- Example: "export ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST"
- Caveat: "These environment variables (ROS_AUTOMATIC_DISCOVERY_RANGE and ROS_STATIC_PEERS) are **not supported** by rmw_zenoh."

b) **Correction:** the variable arrived in **Iron** (May 2023), not Jazzy. Iron is where ROS_LOCALHOST_ONLY was deprecated. Source: https://raw.githubusercontent.com/ros2/ros2_documentation/rolling/source/Releases/Release-Iron-Irwini.rst
- "It could be limited to the same machine by setting the environment variable ROS_LOCALHOST_ONLY, but any additional configuration required configuring the middleware directly … ROS Iron retains the same default discovery behavior, but deprecates ROS_LOCALHOST_ONLY in favor of more granular options."
- The Kilted and Lyrical release notes do not mention ROS_LOCALHOST_ONLY, so its removal was not confirmed.

---

## E. PX4 (docs.px4.io, main branch) and uXRCE-DDS

a) ROS 2 User Guide (curl): https://docs.px4.io/main/en/ros2/user_guide.html
- Recommended platform: "The supported and recommended ROS 2 platform for working with PX4 is ROS 2 "Jazzy" LTS on Ubuntu 24.04." / "If you're working on Ubuntu 22.04 you can use ROS 2 "Humble" LTS instead."
- Agent clone, Jazzy tab (HTML id "jazzy-pane"): "git clone -b v2.4.3 https://github.com/eProsima/Micro-XRCE-DDS-Agent.git"
- Agent clone, Humble tab ("humble-pane"): "git clone -b v2.4.2 https://github.com/eProsima/Micro-XRCE-DDS-Agent.git"
- Run: "MicroXRCEAgent udp4 -p 8888"
- "The PX4 simulator starts the uXRCE-DDS client automatically, connecting to UDP port 8888 on the local host."
- Architecture: "For ROS 2 to communicate with PX4, uXRCE-DDS client must be running on PX4, connected to a micro XRCE-DDS agent running on the companion computer."
- Versioning: "Starting from PX4 v1.16, in which message versioning was introduced, ROS 2 applications may use a different version of message definitions than those used to build PX4. This requires the ROS 2 Message Translation Node to be running to ensure that messages can be converted and exchanged correctly."
- Caution: the same page's `ros2 topic echo` example still uses "/fmu/out/vehicle_status" with no suffix, from older sample output.

b) uXRCE-DDS middleware page (curl): https://docs.px4.io/main/en/middleware/uxrce_dds.html
- Default port: "UXRCE_DDS_PRT: Use this to specify the agent UDP listening port. The default value is 8888."
- "the PX4 simulator runs the uXRCE-DDS client over UDP on port 8888, so to connect to the simulator you would start the agent with the command: MicroXRCEAgent udp4 -p 8888"
- Version table (ROS 2 / fast-dds / required Agent / UXRCE_DDS_CLIENT_USE_DDS_V3): Foxy 2.0.x / 2.4.2 / unset; Humble 2.6.x / 2.4.2 / unset; Jazzy 2.14.0 / 2.4.3 / unset; Kilted 2.14.4 / 2.4.3 / unset; Lyrical 3.6.x / 3.0.2 / set; Rolling 3.6.x / 3.0.2 / set.
- "There are two main major active Micro XRCE-DDS versions: v2.x and v3.x. … in ROS 2 applications the DDS version is locked down by the chosen ROS 2 distribution: v3.x is required if you want to use the latest ROS 2 distributions." "PX4 v1.18 In its default configuration uxrce_dds_client is built targeting Micro XRCE-DDS v2.x."
- Command-line example: "uxrce_dds_client start -t udp -p 8888 -h 192.168.0.100 -n drone"

c) Offboard mode (curl): https://docs.px4.io/main/en/flight_modes/offboard.html
- "PX4 requires that the external controller provides a continuous 2Hz "proof of life" signal, by streaming any of the supported MAVLink setpoint messages or the ROS 2 OffboardControlMode message. The stream should be active before switching to Offboard mode, and PX4 will trigger the configured Offboard-loss failsafe action (COM_OBL_RC_ACT) if proof-of-life messages are not received within the timeout configured by COM_OF_LOSS_T."
- "The vehicle must already be receiving a stream of MAVLink setpoint messages or ROS 2 OffboardControlMode messages before arming in offboard mode or switching to offboard mode when flying."
- ROS 2 detail: "When using ROS 2 the proof that the external source is alive is provided by a stream of OffboardControlMode messages, while the actual setpoint is provided by publishing to one of the setpoint uORB topics, such as TrajectorySetpoint."

d) ROS 2 offboard example (curl): https://docs.px4.io/main/en/ros2/offboard_control.html
- "PX4 requires that the vehicle is already receiving OffboardControlMode messages before it will arm in offboard mode, or before it will switch to offboard mode when flying. In addition, PX4 will switch out of offboard mode if the stream rate of OffboardControlMode messages drops below approximately 2Hz."
- "The loop runs on a 100ms timer. For the first 10 cycles it calls publish_offboard_control_mode() and publish_trajectory_setpoint() …". The code comment reads "// Change to Offboard mode after 10 setpoints".
- Note: the docs say "continuous 2Hz" and "drops below approximately 2Hz", not "faster than 2 Hz". "More than 2 Hz" is a fair paraphrase. The example streams at 10 Hz.

e) Message versioning (curl): https://docs.px4.io/main/en/ros2/px4_ros2_msg_translation_node.html (marked "PX4 v1.16 Experimental")
- "To support the coexistence of different versions of the same messages within the ROS 2 domain, the ROS 2 topic-names for publications, subscriptions, and services include their respective message version as a suffix. This naming convention takes the form <topic_name>_v<version>"
- "On the PX4 side, the DDS client automatically adds the version suffix if a message definition contains the field uint32 MESSAGE_VERSION = x."
- "Version 0 of a topic means that no _v<version> suffix should be added."
- "Starting from PX4 v1.16, the PX4-Autopilot msg/ and srv/ directories are structured as follows:" (msg/versioned/ …). Its examples ("e.g. MESSAGE_VERSION = 3") are illustrative only.
- Current values from the PX4 repo, main at commit 9230203 (raw GitHub): msg/versioned/VehicleStatus.msg "uint32 MESSAGE_VERSION = 5"; VehicleCommand.msg "uint32 MESSAGE_VERSION = 1"; VehicleLocalPosition.msg "uint32 MESSAGE_VERSION = 1"; TrajectorySetpoint.msg "uint32 MESSAGE_VERSION = 0". OffboardControlMode.msg sits in msg/ (unversioned). By the rule above, the topics are /fmu/out/vehicle_status_v5, /fmu/in/vehicle_command_v1 and /fmu/out/vehicle_local_position_v1, while /fmu/in/trajectory_setpoint and /fmu/in/offboard_control_mode have no suffix. These names are inferred; no PX4 page lists them. Versions change between releases, so tell readers to run `ros2 topic list` rather than hard-code names.

---

## F. Skydio 2 and NVIDIA Jetson TX2

a) NVIDIA Technical Blog, "Inception Spotlight: New Skydio 2 Drone Powered by NVIDIA Jetson", Oct 01, 2019 (curl): https://developer.nvidia.com/blog/skydio-2-jetson-tx2-drone/
- "Skydio, an NVIDIA Inception member, released the Skydio 2 drone powered by an NVIDIA Jetson TX2 processor."
- "Comprised of six 4K cameras, with an NVIDIA Jetson TX2 as the processor for the autonomous system, Skydio 2 is capable of flying for up to 23 minutes at a time"
- "The Jetson TX2 has 256 GPU cores and is capable of 1.3 trillion operations a second. According to the team, the drone uses nine custom deep neural networks that help the drone track up to 10 objects while traveling at speeds of 36 miles per hour."

b) Skydio blog, "Skydio Autonomy™. A New Age Of Drone Intelligence.", July 31, 2020 (curl): https://www.skydio.com/blog/skydio-autonomy-tm-a-new-age-of-drone-intelligence
- "Our aircraft carry the Nvidia TX2 — the fastest, most power-efficient embedded AI computing device available — and six fisheye, 4K navigation cameras that see everything around the drone"
- "The six navigation cameras on Skydio drones have no blind spots"

---

## G. Indian example

G1. Indian company, Jetson-based drone compute (official company store page, curl): https://store.vecros.com/collections/made-in-india-edge-computing-robotics-autonomous-systems-hardware
- "Products include the JETCORE series of NVIDIA Jetson carrier boards, JETCORE FC, specialized daughter boards designed for seamless integration across drones, robotic platforms, industrial automation systems, and AI edge deployments."
- "Designed and developed in India, these platforms offer high-performance computing, reliable flight control, modular connectivity, and rapid system integration …"
- Kits listed: "Jasper Autonomous Drone Kit – JetCore + Jetson Xavier NX, Livox Mid-360, Cube Orange+"; "Micro Drone Kit: Jetcore + Jetson Xavier NX, Intel RealSense, JetSLAM".
- ArduPilot's official docs for the board (curl): https://ardupilot.org/copter/docs/common-vecros-JetcoreFC.html. It says: "DroneCore.Pilot - top board for control of the aircraft containing Jetson Xavier NX Companion Computer / CubePilot Cube autopilot running ArduPilot firmware"; "JETCORE-FC provides easy to use ROS based software stack supporting development of autonomous applications."; "Weight 247g - including Cube orange, Xavier NX, Xavier heatsink with fan"; "Power supply range: 12V – 35V (6S LiHV)".
- City (Bengaluru), founding year and founders appear only in press coverage found by search, not on an official page. NOT VERIFIED.

G2. Indian government programme on autonomous drones (official institute site, curl): https://tihan.iith.ac.in/
- "TiHAN IIT Hyderabad | Technology Innovation Hub for Autonomous Navigation"
- "India's first Autonomous Navigation Testbed" / "State-of-the-art testbed for Autonomous Navigation (Aerial & Terrestrial) Technology development and thorough validation before going for real field deployment Facilities."
- "Design and Developing Multi-Sensor perception, path planning, and control navigation for UAVs ranging from micro to heavy payload drones, (AirTaxi) integrating multimodal perception and AI-driven decision-making."
- "Online Certificate Program on Autonomous Drone Technology"
- Funding: the page shows "Supported By:" with logo images whose alt text is "NMICPS Logo" and "DST Logo". No sentence on the page states the DST/NM-ICPS funding; only the logos show it.
- No Jetson or Raspberry Pi mention on this page.

Not found from official pages: ideaForge, Garuda Aerospace, Throttle Aerospace, DRDO, IISc or IIT pages stating a Jetson or Raspberry Pi companion computer (a single search found nothing). Drone Shakti was not checked.

---

## Could not verify

1. **Raspberry Pi 5 exact announcement day.** The launch post's body has no date visible to the extractor; the earliest comment is 28 Sep 2023. "2023" and "end of October" availability are verified; "28 September 2023" is inferred.
2. **Raspberry Pi 5 price today vs launch.** Both are verified, but they differ a lot: launch $60 (4 GB) / $80 (8 GB); Nov 2026 product brief $110 / $175. No price is given in INR.
3. **"Faster than 2 Hz" wording (PX4).** The docs say "continuous 2Hz" and "drops below approximately 2Hz". No exact "faster than 2 Hz" sentence was found.
4. **PX4 concrete versioned topic names** (e.g. vehicle_status_v5, vehicle_command_v1). These are derived from the documented rule plus the current main-branch .msg files; no PX4 doc page lists them.
5. **Ingenuity navcam frame rate.** 30 Hz is verified for flight (2021 blog). The 2018 design paper says "10 frames/sec", so the two primary sources conflict for different phases.
6. **Ingenuity's Snapdragon clock as flown.** 2.26 GHz is verified only from the 2018 design paper ("candidate parts"). No NASA page with as-flown clock speeds was fetched.
7. **NASA landing press kit PDF** (jpl.nasa.gov/news/press_kits/mars_2020/download/ingenuity_landing_press_kit.pdf). Not fetched; the press-kit web page fetched had no processor details.
8. **ROS_LOCALHOST_ONLY removal date.** Deprecation in Iron is verified; its removal in any later distro was not found.
9. **Orin NX "official" TOPS/power.** The NVIDIA page gives two different figures (prose: 100 TOPS, 10–25 W; table: 157/117 TOPS, 10–40 W). Both are quoted; which one to print is an editorial choice.
10. **RK3588 CPU clock speeds.** Not on the Rockchip page; Radxa ROCK 5B docs were not fetched.
11. **Jetson Orin Nano Super price in India (INR).** Not verified; only US$249 is.
12. **Indian company location and details** (Vecros in Bengaluru, founders, NVIDIA Inception membership). Seen only in secondary press, not on an official page.
13. **Indian drone makers** (ideaForge, Garuda Aerospace, Throttle Aerospace), **DRDO, IISc, Drone Shakti**. No official page found stating a Jetson or Raspberry Pi companion computer: NOT FOUND.

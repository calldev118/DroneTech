# Chapter 43: outside facts, with sources and the date read

Read on 18 December 2026 unless another date is given. "Q:" lines are short exact
quotations; `check_tools.py` checks that the chapter's numbers agree with them.
Where a page could not be read directly, the line says how the fact was found.

## Matternet M2: type certificate by durability and reliability testing

Federal Register, 87 FR 10699-10710, 25 February 2022, "Airworthiness Criteria:
Special Class Airworthiness Criteria for the Matternet, Inc. M2 Unmanned Aircraft",
docket FAA-2020-1085, effective 28 March 2022. Read as text through the Federal
Register's public API (document 2022-03867); the web page itself asked for a
browser check, which was not bypassed.

- Q: Matternet, Inc. (Matternet) applied to the FAA on May 21, 2018, for a special class type certificate under Title 14, Code of Federal Regulations (14 CFR) 21.17(b)
- Q: The Model M2 UA has a maximum gross takeoff weight of 29 pounds.
- Q: approximately 50 inches in width, 50 inches in length, and 10 inches in height
- Q: up to a ratio of 20 UA to 1 pilot
- Q: a maximum operating altitude of 400 feet above ground level (AGL), a maximum cruise speed of 39 knots
- Q: the FAA changed the prefix of each section from ``UAS'' to ``D&R.''
- Q: The durability and reliability must be demonstrated by flight test in accordance with the requirements of this section and completed with no failures that result in a loss of flight, loss of control, loss of containment, or emergency landing outside the operator's recovery area.
- Q: The FAA has determined that there is no acceptable percentage of failures in testing.
- Q: the minimum hours of reliability testing will be less for a UA conducting agricultural operations in a rural environment than if the same aircraft will be conducting package deliveries in an urban environment.
- Q: Tests must not require exceptional piloting skill or alertness.
- Q: No maintenance beyond the intervals established in the ICA will be allowed to show compliance with this section.
- Sections: D&R.001 Concept of Operations, .005 Definitions, .100 UA Signal Monitoring and Transmission, .105 UAS AE Required for Safe UA Operations, .110 Software, .115 Cybersecurity, .120 Contingency Planning, .125 Lightning, .130 Adverse Weather Conditions, .135 Flight Essential Parts, .200 Flight Manual, .205 Instructions for Continued Airworthiness, .300 Durability and Reliability, .305 Probable Failures, .310 Capabilities and Functions, .315 Fatigue, .320 Verification of Limits.
- D&R.300(b) lists 13 conditions to cover (distance, duration, route complexity, weight, CG, density altitude, temperature, airspeed, wind, weather, night if requested, energy storage capacity, aircraft-to-pilot ratio).
- D&R.305(a) probable failures: propulsion, C2 link, GPS, flight control components with a single point of failure, control station, other AE.

- Proposed criteria: Federal Register document 2020-25664, "Airworthiness Criteria: Special Class Airworthiness Criteria for the Matternet, Inc. M2", proposed rule published 20 November 2020 (Federal Register API search for "Matternet", read 18 December 2026).

Type and production certificates (secondary sources, through a web search):
- Type certificate, September 2022 (announced 7 September 2022), a special class under 21.17(b), after about four years: Hogan Lovells case study; AVweb, "First Drone Earns FAA Type Certificate"; Aviation Week.
- Production certificate: Matternet press release, 30 November 2022 (investor.matternet.com); built in Mountain View, California.

## ASTM F3478

- ASTM store page: F3478-20, "Standard Practice for Development of a Durability and Reliability Flight Demonstration Program for Low-Risk Unmanned Aircraft Systems (UAS) under FAA Oversight" (22 pages).

## NASA Systems Engineering Handbook (nasa.gov/reference)

- Phases (section 3.0): Pre-Phase A: Concept Studies; Phase A: Concept and Technology Development; Phase B: Preliminary Design and Technology Completion; Phase C: Final Design and Fabrication; Phase D: System Assembly, Integration and Test, Launch; Phase E: Operations and Sustainment; Phase F: Closeout.
- Reviews by phase (from a summary of section 3.0, not a verbatim read; ASSUMED in detail): A: SRR, MDR/SDR; B: PDR; C: CDR, PRR, SIR; D: TRR, SAR, ORR, FRR; E: PLAR, CERR, DR; F: DRR.
- Q: the Product Verification Process answers the critical question, "Was the end product realized right?" The Product Validation Process addresses the equally critical question, "Was the right end product realized?"
- Q: Analysis: The use of mathematical modeling and analytical techniques to predict the suitability of a design to stakeholder expectations based on calculated data
- Q: Demonstration: Showing that the use of an end product achieves the individual specified requirement. It is generally a basic confirmation of performance capability, differentiated from testing by the lack of detailed data gathering.
- Q: Inspection: The visual examination of a realized end product.
- Test (from the summary, not verbatim): the use of an end product to obtain detailed data needed to verify performance.

## Quality management standards

- ISO 9001:2026 published 16 September 2026 (ISO news release, "ISO launches update to world's most widely used quality management standard", iso.org/news/2026/09; ISO TC 176/SC 2 news "ISO 9001:2026 has been released!"). Read through a web search; iso.org returned 403 to the fetch tool. It replaces ISO 9001:2015 and its 2024 amendment; the transition period for certificates (about three years) is from third-party sites: ASSUMED.
- AS9100 rev D (2016) is still the aerospace standard; its successor will carry the IAQG prefix "IA" (IA9100). Publication expected late 2026 or early 2027 (NASA SMA news, 17 April 2024; BSI blog): not confirmed published on 18 December 2026.

## Environmental test standards

- MIL-STD-810H (31 January 2019), Change Notice 1 (2022). Methods: 500.6 Low Pressure (Altitude), 501.7 High Temperature, 502.7 Low Temperature, 503.7 Temperature Shock, 505.7 Solar Radiation, 506.6 Rain, 507.6 Humidity, 510.7 Sand and Dust, 514.8 Vibration, 516.8 Shock (DSIAC course list, Trenton Systems excerpts; through a web search). The standard's own advice: methods are to be "selected and tailored".
- NASA GSFC-STD-7000B (GEVS), approved 28 April 2021. Table 2.4-3, generalized random vibration test levels, components (ELV) 22.7 kg or less, qualification: 20 Hz 0.026 g2/Hz; 20-50 Hz +6 dB/oct; 50-800 Hz 0.16 g2/Hz; 800-2000 Hz -6 dB/oct; 2000 Hz 0.026 g2/Hz; overall 14.1 Grms (as reproduced by Vibration Research; the standard's PDF not read).
- JSS 55555 (Indian Joint Services Specification), "Environmental Test Methods for Electronic and Electrical Equipment" (revision 2, 2000; first 1979). IS 9000 (BIS) "Basic environmental testing procedures for electronic and electrical items", drawn partly from JSS 55555; some parts superseded by IS/IEC 60068-2 parts (e.g. damp heat, cyclic: IS/IEC 60068-2-30).

## India: supply chain, batteries, liability

- Indian Army, 7 February 2025 (Defense Mirror, citing the Times of India): contracts for 400 logistics drones (200 medium-altitude, 100 heavy-weight, 100 light-weight), "worth over INR 230 crore ($26.3 million)", cancelled "after discovering that domestic manufacturers had used Chinese components, raising cybersecurity concerns". Q: Drone manufacturers must now provide comprehensive certifications, and the procurement process will involve enhanced counter-checking and technical validation.
- Lithium-ion cells and batteries: IS 16046 (Part 2):2018 (IEC 62133-2:2017) under the Electronics and Information Technology Goods (Requirement of Compulsory Registration) Order, 2021, BIS registration (through a web search, secondary sources). Whether a drone's own pack is in scope: ASSUMED unclear, ask BIS.
- Battery Waste Management Rules, 2022: published 24 August 2022 (PIB); extended producer responsibility: producers, including importers, are responsible for collecting and recycling or refurbishing waste batteries; replace the Batteries (Management and Handling) Rules, 2001. Amendment Rules, 2025: EPR registration number on the battery or equipment.
- Consumer Protection Act, 2019, Chapter VI (product liability, sections 82-87), in force 20 July 2020; section 84: a product manufacturer is liable if the product contains a manufacturing defect or is defective in design (and other grounds). Read through commentary: check the Act's text before relying on it.
- ideaForge: red herring prospectus dated 19 June 2023; a single manufacturing facility in Navi Mumbai of about 21,000 sq ft on leave-and-licence premises (IPO notes; risk factor in the DRHP of 10 February 2023).

## Prices used in Lab 43.3 (Indian online listings found by a web search)

- Holybro Pixhawk 6C with PM02: Rs 33,560 (Robocraze; MRP Rs 38,499). Pixhawk 6C Mini: Rs 21,299 (Indian Hobby Center, including GST).
- T-Motor MN2212 V2.0 KV780/KV920: USD 46.90 (store.tmotor.com).
- SIYI ZT6: Rs 2,14,999 excluding GST (uavgarage.com); USD 2,575-3,700 elsewhere.
- Raspberry Pi 5 8 GB: Rs 6,955-8,530 (ThinkRobotics buying guide, 2025).
- Molicel P45B: Rs 450-550 (Chapter 12).
Every other price in Lab 43.3 is ASSUMED. Prices change monthly: check before buying.

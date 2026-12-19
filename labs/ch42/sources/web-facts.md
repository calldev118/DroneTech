# Chapter 42: facts from sources outside this repository

Read between 17 and 18 December 2026. Quotations are exact (the OCR of scanned pages was
checked against the page images where it was unclear). `check_tools.py` checks that the
chapter's numbers agree with the lines marked **Q:** and with `drone-rules-2021-ocr.txt`.
Every fact here has a "read on" date because rules change: Lab 42.6 (`tracker.py`) lists
what must be read again and when.

Documents downloaded (first 16 hex digits of SHA-256, size in bytes):

| Document | SHA-256 (16) | Bytes | From |
|---|---|---|---|
| Drone Rules, 2021 as published (book reprint, 24 scanned pages) + Drone (Amendment) Rules, 2023 + PIB 5 Oct 2023 | 3ad156f63872df15 | 10,868,434 | <https://indiacinehub.gov.in/sites/default/files/2024-04/drone_rules_2021_with_2023_amendment_1.pdf> |
| Drone (Amendment) Rules, 2023, G.S.R. 715(E) (Gazette, 2 pages) | cfbfd75f53bcdc4b | 188,869 | <https://www.civilaviation.gov.in/sites/default/files/2023-10/Drone%20(Amendment)%20Rules,%202023.pdf> |
| Drone (Amendment) Rules, 2022, G.S.R. 108(E) (Gazette, 3 pages) | 9f1fdfcabf29807e | 562,079 | <https://www.civilaviation.gov.in/sites/default/files/2025-11/drone-amendment-rules-2022-dated-11-feb-2022.pdf> |
| Bharatiya Vayuyan Vidheyak, 2024 as passed by Lok Sabha (PRS copy) | bbfc26de614b0855 | 695,843 | <https://prsindia.org/files/bills_acts/bills_parliament/2024/As%20passed%20by%20LS_%20Bharatiya%20Vayuyan%20Vidheyak,%202024.pdf> |
| Draft Civil Drone (Promotion and Regulation) Bill, 2025, with MoCA circular of 16 Sep 2025 | ddb007d898cd319b | 3,862,357 | <https://www.civilaviation.gov.in/sites/default/files/2025-09/Draft%20Civil%20Drone%20(Promotion%20and%20Regulation)%20Bill%202025.pdf> |
| National UTM Policy Framework, 24 Oct 2021 | 40871341debbab81 | 813,329 | <https://www.civilaviation.gov.in/sites/default/files/migration/National-UTM-Policy-Framework-2021_24_Oct_2021.pdf> |
| PIB backgrounder "India's Drone Ecosystem", 17 Feb 2026 | c873e2d04d025261 | 591,596 | <https://static.pib.gov.in/WriteReadData/specificdocs/documents/2026/feb/doc2026217793801.pdf> |

The 24 scanned pages of the Drone Rules have no text layer; they were read with Tesseract
5.5.0 (unpacked from Debian's packages into `tools/ocr/`, not committed) at 300 dpi. The
text is `sources/drone-rules-2021-ocr.txt`. It is the rules *as first published* (25 Aug
2021), so it still says "remote pilot licence"; the 2022 amendment below changes that.
The Gazette at egazette.gov.in could not be downloaded (its TLS certificate chain did not
verify here, and no check was bypassed).

## The Drone Rules, 2021 (G.S.R. 589(E), 25 August 2021), read 18 Dec 2026

- Footnote: "Vide Noti. No. G.S.R. 589(E), Extra., Part II, S. 3(i), dated 25-08-2021".
- Rule 2(2): **Q:** "The provisions of the Aircraft Rules, 1937 shall not apply to unmanned aircraft systems except in case of an unmanned aircraft system with maximum all-up-weight of more than 500 kilograms"
- Rule 3 "accident": a person "fatally or seriously injured or where the unmanned aircraft
  system sustains significant damage or goes missing or is completely inaccessible".
- Rule 3 "green zone": **Q:** "upto a vertical distance of 400 feet or 120 metre that has not been designated as a red zone or yellow zone" ... "and the airspace upto a vertical distance of 200 feet or 60 metre above the area located between a lateral distance of 8 kilometre and 12 kilometre from the perimeter of an operational airport"
- Rule 3 "yellow zone": operations "restricted and shall require permission from the
  concerned air traffic control authority"; above 400 ft in the green zone and above 200 ft
  in the 8–12 km band "shall be designated as yellow zone".
- Rule 3 "red zone": operations "shall be permitted only by the Central Government".
- Rule 3 "model remotely piloted aircraft system": **Q:** "with all-up weight not exceeding twenty-five kilograms, used for educational, research, design, testing or recreational purpose only and operated within visual line of sight"
- Rule 4: categories aeroplane, rotorcraft, hybrid; sub-categories RPAS, model RPAS,
  autonomous UAS.
- Rule 5 (maximum all-up weight including payload): nano ≤ 250 g; micro > 250 g, ≤ 2 kg;
  small > 2 kg, ≤ 25 kg; medium > 25 kg, ≤ 150 kg; large > 150 kg.
- Rule 6: no operation unless the UAS "conforms to a type certificate or is exempted".
- Rule 7: standards on QCI's recommendation, which "may promote" made-in-India technology
  and "Navigation with Indian Constellation".
- Rule 9: Form D-1; **Q:** "within sixty days from the date of receipt of the application" (QCI or testing entity report); DGCA issues the TC "within fifteen days of receiving such test report".
- Rule 11: imports "regulated by the Directorate General of Foreign Trade".
- Rule 12: safety features the Government "may, in future" notify: "'No Permission-No
  Takeoff' hardware and firmware", "Real-time tracking beacon", "Geo-fencing capability";
  owners get **Q:** "not less than six months from the date of publication of such notification"
- Rule 13: no TC needed "for manufacturing or importing"; no TC for operating "(a) a model
  remotely piloted aircraft system; and (b) a nano unmanned aircraft system".
- Rule 14: no operation "without first registering it on the digital sky platform and
  obtaining a unique identification number, unless exempted".
- Rule 15(3)–(4): UIN linked to the serial numbers of the UAS, flight control module and
  remote pilot station; a replaced module must be updated **Q:** "within a period of seven days from the date of such replacement or before operating such unmanned aircraft system, whichever is earlier"
- Rule 19: airspace map **Q:** "with a horizontal resolution equal or finer than 10 meters"
- Rule 20: map "programmatically accessible through a machine readable Application
  Programming Interface".
- Rule 21: remote pilot "shall mandatorily verify the digital sky platform" before each
  operation. Rule 22: prior permission in red and yellow zones, none in green.
- Rule 23: a zone change takes effect **Q:** "no sooner than seven days after the date of such update"
- Rule 24: temporary red zone by State/UT/law enforcement **Q:** "for a period not exceeding ninety six hours at a time" ... by "an officer not below the rank of Superintendent of Police"; UIN holders within "five kilometre" of it to be informed, but no message "shall not absolve a remote pilot".
- Rule 26 safe operation; 27 no arms or explosives without permission; 28 dangerous goods
  per the Aircraft (Carriage of Dangerous Goods) Rules, 2003; 29 right of way to manned
  aircraft.
- Rule 30: **Q:** "No later than forty-eight hours after an accident" ... "report the accident to the Director General through the digital sky platform".
- Rule 33: 18 to 65 years, class tenth, training from an RPTO. Rule 34: RPTO applies in
  Form D-4 "within seven days" of the pilot passing. Rule 35: valid "for a period of ten
  years". Rule 36: no licence needed for "(a) operating a nano unmanned aircraft system;
  and (b) operating a micro unmanned aircraft system for non-commercial purposes".
- Rule 39–40: RPTO authorisation in Form D-5, decided within sixty days, valid ten years.
- Rule 42: no TC, UIN, prior permission or licence for R&D by government-recognised R&D
  entities, recognised educational institutions, DPIIT-recognised startups, authorised
  testing entities and manufacturers with a GSTIN, **Q:** "within a green zone and within the premises of the person where such research, development and testing is being carried out or within an open area in a green zone under such person's control."
- Rule 43: UTM policy framework "within sixty days", including "corridors".
- Rule 44(1): Motor Vehicles Act, 1988 applies "mutatis mutandis" to third-party insurance;
  **Q:** "Provided that a nano unmanned aircraft system may operate without third party insurance."
- Rule 46 fees (page image checked): type certificate ₹100; issue, transfer or
  deregistration of UIN ₹100; issue or renewal of remote pilot licence ₹100; RPTO
  authorisation or renewal ₹1,000. QCI, testing entities and RPTOs "may collect
  market-linked service charges".
- Rule 48: Government may exempt any person or class of persons.
- Rule 49(2): contravention of Rule 22 (zones) and Rule 27 (arms) **Q:** "shall be cognizable and non-compoundable"; 49(3) defence for "stress of weather or other unavoidable cause".
- Rule 50: **Q:** "levy a penalty not exceeding rupees one lakh"
- Rule 55: repeals the UAS Rules, 2021.

## Amendments

- Drone (Amendment) Rules, 2022, G.S.R. 108(E), New Delhi, 11 February 2022 (Gazette text
  read): "Remote Pilot Certificate" means the certificate issued by an authorised RPTO
  under rule 34; Part VI heading becomes "REMOTE PILOT CERTIFICATE"; "licence" becomes
  "certificate" in Parts VI, VII, VIII and XII; rule 34(4) (DGCA's separate licence) omitted;
  rule 16's date changed to "on or before the thirty-first day of March, 2022".
- Drone (Amendment) Rules, 2023, G.S.R. 715(E), 27 September 2023 (Gazette text read):
  Form D-4 serial 5 becomes **Q:** "Indian Passport Number or government issued proof of identity and government issued proof of address i.e., a Voter's ID card, Ration Card or Driving License"
- PIB, 5 Oct 2023 (page 26 of the reprint above): **Q:** "The prerequisite of having a passport was becoming a hurdle for aspiring drone pilots especially in the agricultural sector across rural India."
- Drone (Amendment) Rules, 2024, G.S.R. 515(E), notified 21 August 2024: same change in
  Forms D-2 and D-3. Source: MoCA SDIT Division page
  <https://www.civilaviation.gov.in/sdit-section> ("Last Updated: 15/12/2026"), which lists
  the 2022, 2023 and 2024 amendments and no later one: **Q:** "Drone (Amendment) Rules, 2024 – Removed the mandatory passport requirement in Forms D-2 and D-3 (registration, de-registration and transfer of drones). Notification date: 21.08.2024". The G.S.R. number is from
  secondary summaries (TeamLease RegTech, Complinity); the Gazette copy was not read.
- The same MoCA page: **Q:** "Drone registration (UIN), type certificate, Remote Pilot Certificate and airspace permissions: Apply online on the eGCA Platform"

## The Act

- Bharatiya Vayuyan Adhiniyam, 2024: Act No. 16 of 2024, assent 11 December 2024 (India
  Code record 20589); in force 1 January 2025 by S.O. 5646(E) of 31 December 2024 (as
  reported by AdvocateKhoj and Business Standard; the S.O. itself was not read).
- Section 2(3) (as passed): **Q:** "“aircraft” means any machine that can derive support in the atmosphere from reactions of the air, other than reactions of the air against the earth’s surface"
- Section 43(1) repeals the Aircraft Act, 1934; 43(2): anything done "including any rule,
  regulation, notification ... or any licence, certificate, approval, permission or
  exemption granted ... shall, in so far as it is not inconsistent with the provisions of
  this Act, be deemed to have been done or taken under the corresponding provisions of this
  Act."
- Bharatiya Vayuyan Niyam, 2026: replaces the Aircraft Rules, 1937 and Part IX of the
  Aircraft Rules, 1920 from 1 January 2027. PIB factsheet
  <https://www.pib.gov.in/FactsheetDetails.aspx?id=151161&NoteId=151161&ModuleId=16&reg=48&lang=2>
  (read 18 Dec 2026): **Q:** "Coming into force on 1 January 2027" and "comprises 220 rules organized into eight chapters and six schedules". The factsheet does not mention drones.
  The same factsheet: **Q:** "the rise in operational airports from 74 in 2014 to 166 as of October 2026"
  Notification dated 26 October 2026, Gazette 31 October 2026 (Legal 500 article,
  23 Nov 2026); the rules' text was not read.

## Draft Civil Drone (Promotion and Regulation) Bill, 2025 (MoCA PDF read 18 Dec 2026)

- MoCA circular AV-29012/2/2023-SDIT-MOCA, 16 September 2025; comments "latest by 30th
  September, 2025" (later reported extended to 15 October 2025).
- Section 2(3): does not apply above 500 kg (BVA 2024 and its rules apply).
- Section 6(1): **Q:** "No person shall own or operate an unmanned aircraft system unless it has been registered and issued with an UIN"; 6(2): no sale or transfer, "offline mode or through online mode", unless registered.
- Section 7: no manufacture, assembly, sale or transfer without a type certificate or
  exemption. Section 8: mandatory safety and security features; 8(2) no tampering.
- Section 9: third-party insurance for every UAS, rules may exempt.
- Section 23: no individual shall operate without a remote pilot certificate (no exemption
  in the section itself).
- Section 27(8): red/yellow-zone violations **Q:** "cognizable and non-compoundable offence, and shall be punishable with an imprisonment of which may extend upto three years or fine Which may extend upto 1 lakh or with both"
- Section 35(1): violations of sections 6, 7, 8, 23, 24, 25, 34: imprisonment up to one year
  or fine up to one lakh or both.
- Section 51(1): repeals "The Drone Rules, 2021, Drone (Amendment) Rules, 2022 and Drone
  (Amendment) Rules, 2023" after rules are made (the 2024 amendment is not named).
- Status: not introduced in Parliament as of the sources found (IJLRA paper, March 2026;
  DroneVex guide, November 2026); MoCA's SDIT page (15 Dec 2026) lists the Drone Rules,
  2021 as in force. ASSUMED still a draft on 18 Dec 2026.

## Government releases (PIB), read 18 Dec 2026

- PRID 1749154, 26 Aug 2021, "30 key features": forms 25 → 5, fee types 72 → 4; licence fee
  "reduced from INR 3000 (for large drone) to INR 100"; **Q:** "Yellow zone reduced from 45 km to 12 km from the airport perimeter."; coverage 300 → 500 kg; "No restriction on foreign ownership in Indian drone companies"; "Importing and manufacturing drones purely for exports are exempt from type certification and unique identification number"; "Maximum penalty for violations reduced to INR 1 lakh"; NPNT, tracking beacon, geo-fencing "to be notified in future. A six-month lead time".
- PRID 1757850, 24 Sep 2021 (airspace map): **Q:** "above ground in the area located between 5-8 km from the perimeter of an operational airport" (yellow); "In green zones, no permission whatsoever is required for operating drones with an all-up weight upto 500 kg"; yellow permission from "AAI, IAF, Navy, HAL etc."
- PRID 1986162, 14 Dec 2023 (Lok Sabha reply): airspace map 24 Sep 2021 "opening up nearly
  90% of Indian airspace as a green zone"; PLI notified 30 Sep 2021; UTM framework 24 Oct
  2021; agricultural drone grants 22 Jan 2022; all forms online 26 Jan 2022; certification
  scheme 26 Jan 2022; Drone Shakti in the Budget of 1 Feb 2022; **Q:** "Drone Import policy has been notified on 9th February 2022, banning import of foreign drones and freeing up import of drone components."; 2022 amendment 11 Feb 2022; 2023 amendment 27 Sep 2023.
- PRID 2037357, 26 Jul 2024 (Rajya Sabha reply 22 Jul 2024): 16,000 RPCs, 116 RPTOs,
  **Q:** "70 UAS models have been type certified by the DGCA"; 48 makers; PLI: 23 MSMEs shortlisted, 11 component makers.
- PIB backgrounder, 17 Feb 2026 (PDF above and PRID 2228954): **Q:** "As of February 9, 2026, 38,575 drones have been successfully registered"; **Q:** "39,890 Remote Pilot Certificates (RPCs) have been issued as of February 2026"; **Q:** "approved 244 Remote Pilot Training Organisations"; PLI outlay ₹120 crore; **Q:** "GST on drones was reduced to a uniform 5% in September 2025"; registration, RPC, TC and RPTO authorisation "migrated from Digital Sky platform to eGCA"; flight plan and airspace map stay on Digital Sky; SVAMITVA 3.28 lakh villages (Dec 2025); 1,094 drones to women SHGs, 500+ under Namo Drone Didi.
- PLI (PIB 2021 releases via search): 20 % of value addition, ₹120 crore over three
  financial years. A larger successor ("Drone Shakti" package) was reported in 2025–26
  with differing amounts and was not found notified: ASSUMED not in force.

## UTM, import, certification, radio, privacy, agriculture

- National UTM Policy Framework, 24 Oct 2021: UTM airspace "up to 1000 feet above ground
  level"; RIT via broadcast over Wi-Fi/Bluetooth **Q:** "The operational range of such devices is expected to be less than 100 metres"; RIT via network for all UAS "(except Nano UAS operating in green zones)", "may" (not "shall"); message: UIN, latitude, longitude, barometric altitude, UTC timestamp, heading and ground speed, emergency status.
- DGFT Notification 54/2015-2020, 9 Feb 2022 (WTO import-licensing database entry and law-
  firm notes): drones (ITC HS 8806) prohibited except R&D, defence and security, with a DGFT
  authorisation; components "Free".
- Certification Scheme for UAS (CSUAS), Gazette notification CG-DL-E-26012022-232917 of
  26 Jan 2022 (PIB backgrounder RU-35-01-0053-280122, 28 Jan 2022, SHA-256 68f1bc214abf827a;
  reported as S.O. 347(E)); QCI runs the scheme; DGCA issues the TC (MoCA SDIT page). The
  scheme's own text was not read (ARAI's copy failed TLS verification; not bypassed).
  An article by two QCI staff (Commercial UAV News, 19 Jan 2024): the scheme **Q:** "is structured in accordance with the ISO/IEC 17065 product certification requirements"; assessment by
  "Certification Bodies (CBs), or Authorized Testing Entities (ATEs) being approved by
  Quality Council of India"; **Q:** "the respective CB submits a Statement of Conformity (SoC) to the DGCA for further issuance of Type Certificate"; two stages, first "document
  verification including design documents", then "a meticulous check of physical
  parameters" that "also includes a flight test"; ten criteria covering "performance,
  battery, structure, data link testing and other specified factors".
- ArduPilot (tools/sitl/ardupilot at d9c5097, 14 Nov 2026): `AP_OPENDRONEID_ENABLED` is 0
  by default ("default to off. Enabled in hwdef.dat"); 9 boards have "-ODID" builds
  (Pixhawk6X-ODID, CubeOrange-ODID, ...; no Pixhawk 6C); pre-arm messages include
  "DID_ENABLE must be 1" and "operator location must be set".
- DoT ETA self-declaration on the Saral Sanchar portal: DoT e-services page lists the
  exclusions **Q:** "Radar, Jamming devices, Drones, Satellite equipment" (drone ETA is by
  scrutiny); OM of 9 Sep 2024 extends self-declaration to licence-exempt devices. Fee
  ₹10,000 (2019 clarification). Bands themselves: Chapter 27's `sources/gazette.txt`.
- DPDP Act, 2023 (Act 22 of 2023); DPDP Rules, 2025 notified 13 November 2025 (PIB
  backgrounder 14 Nov 2025): rules 1, 2, 17–21 at once, rule 4 after one year, the main
  duties (notice, consent, security, breach reporting) after 18 months (13 May 2027).
  The Act's Schedule, item 1: failing to take reasonable security safeguards (s.8(5)),
  penalty up to ₹250 crore (PIB explainer, Nov 2025, doc20251117695301; read via search
  19 Dec 2026).
- Spraying: MoA&FW SOP for drone application of pesticides (December 2021); CIB&RC interim
  approval for registered pesticides by drone, 18 April 2022 for two years, extended one
  year from 18 April 2024 (Business Standard, 26 Apr 2024). Later status not found:
  ASSUMED, check with CIB&RC.
- BVLOS: DGCA public notice of 4 July 2026 (as reported by Sigma Chambers' Drone Law
  Brief, July 2026, and others; the notice itself was not read): no BVLOS framework
  notified; RPCs do not authorise BVLOS; no BVLOS without specific authorisation or
  exemption. ASSUMED wording.

## International

- FAA Remote ID (14 CFR Part 89): final rule published 15 Jan 2021; operators' compliance
  16 Sep 2023; enforcement discretion through **Q:** "March 16, 2024" (Federal Register
  2023-20074, 15 Sep 2023; FAA newsroom 15 Mar 2024).
- 14 CFR (Cornell LII, read 18 Dec 2026). 107.3: **Q:** "Small unmanned aircraft means an unmanned aircraft weighing less than 55 pounds on takeoff"; 48.15(b): no registration if operated under 49 U.S.C. 44809 and it **Q:** "weighs 0.55 pounds or less on takeoff"; 107.51: **Q:** "may not exceed 87 knots (100 miles per hour)" and **Q:** "cannot be higher than 400 feet above ground level"; 107.130 (category 3): **Q:** "a transfer of 25 foot-pounds of kinetic energy upon impact from a rigid object"; 89.105: **Q:** "after September 16, 2023, no person may operate an unmanned aircraft within the airspace of the United States unless the operation meets the requirements of § 89.110 or § 89.115"
- FAA Part 108 (BVLOS): NPRM August 2025; final rule under OIRA review since 10 Jul 2026,
  not published by 14 Dec 2026 (trade sources; reginfo.gov not read). ASSUMED not final.
- 14 CFR 107.120 (Chapter 41's sources): 11 ft-lb, 14.91 J (operations over people,
  category 2).
- EASA open category (EASA page "Open Category – Low Risk – Civil Drones", read 18 Dec
  2026): **Q:** "Maintain flight altitude below 120m above ground level."; A1 C0, C1 or privately built < 250 g; A2 C2, **Q:** "Maintain a horizontal distance of 30 m from uninvolved people (can be reduced to 5 m if the low-speed function is activated)."; A3 C3, C4 or privately built up to 25 kg, **Q:** "keep the drone at least 150 m from residential, commercial, industrial, or recreational areas."; privately built = "built by yourself from parts, or assembled from components"; remote ID for C1, C2, C3 from 1 Jan 2024 (EASA FAQ). The same open-category page says all
  open-category drones "with limited exceptions" need remote ID, while other EASA pages name
  only C1, C2, C3 (and the specific category): unclear for a privately built drone in A3,
  so the chapter says "check with the national authority".
- Classes (German LBA "dipul" page): C0 < 250 g, 19 m/s; C1 < 900 g, 19 m/s, remote ID and
  geo-awareness; C2 ≤ 4 kg, low-speed mode 3 m/s; C3 ≤ 25 kg; C4 ≤ 25 kg, no remote ID;
  C5, C6 (STS) < 25 kg, C6 ≤ 50 m/s. C1's 80 J limit is from EASA's Easy Access Rules as
  summarised by a page reader, not read verbatim (EUR-Lex refused automated reads): ASSUMED.
- UK CAA from 1 January 2026 (CAA Drone Code pages via search): Flyer ID from 100 g; Operator
  ID for camera drones of 100 g or more or any drone of 250 g or more; UK0–UK6 class marks;
  remote ID for UK1–UK3 class drones; camera drones of 100 g or more without a class mark
  need remote ID from 1 January 2028.
- ICAO: Annex 6 Part IV (international IFR RPAS operations) and RPAS amendments to Annexes
  8 and 10 applicable 26 November 2026 (ICAO ESAF workshop slides, June 2025; ICAO news
  page on Council adoption). ASSUMED exact dates.
- Gatwick, 19–21 Dec 2018: Chapter 2's sources.

# Chapter 41: facts from sources outside this repository

Read on 18 December 2026. Quotations are exact. `check_tools.py` checks that the
chapter's numbers agree with the lines marked **Q:**. Facts about ArduPilot's code are
read from the local 4.7.3 tree by `check_tools.py` itself and are not repeated here.

## JARUS SORA 2.5 Main Body

JAR-DEL-SRM-SORA-MB-2.5, "JARUS guidelines on Specific Operations Risk Assessment
(SORA)", Edition Number 2.5, Edition Date 13.05.2024, Status Release. Copy read:
<https://www.caa.cz/wp-content/uploads/2024/12/SORA-v2.5-Main-Body-Release-JAR_doc_25.pdf>
(57 pages; text and the page images of Figure 6 and Tables 8 and 14).

- Table 2 (iGRC), columns "1m / approx. 3 ft, 25 m/s", "3m, 35 m/s", "8m, 75 m/s",
  "20 m, 120 m/s", "40 m, 200 m/s"; rows Controlled Ground Area 1 1 2 3 3; <5 2 3 4 5 6;
  <50 3 4 5 6 7; <500 4 5 6 7 8; <5,000 5 6 7 8 9; <50,000 6 7 8 9 10; >50,000 7 8,
  then "Not part of SORA".
- **Q:** "A UA weighing less than or equal to 250 g and having a maximum speed less than or equal to 25 m/s is considered to have an iGRC of 1 regardless of population density."
- **Q:** "Maximum distance between blade tips for multi-copters."
- **Q:** "The maximum speed is conservatively defined as the maximum possible commanded airspeed of the UA, as defined by the designer"
- Table 5: M1(A) sheltering low −1, medium −2; M1(B) operational restrictions medium −1,
  high −2; M1(C) ground observation low −1; M2 impact dynamics reduced medium −1, high −2.
- **Q:** "When applying all the M1 mitigations, the final GRC cannot be reduced to a value lower than the lowest value in the applicable column in Table 2."
- **Q:** "This is in most cases approximately a factor of 10 (90% reduction)"
- **Q:** "In case the mitigation influences the descent behaviour of the UA, for example by using a parachute, the ground risk buffer size should be redefined"
- **Q:** "A final GRC higher than 7 is out of the scope of SORA and should be handled in the certified category."
- Figure 6 (ARC assignment): atypical airspace → ARC-a; above FL600 → ARC-b; airport or
  heliport environment → ARC-d in class B, C or D airspace, else ARC-c; above 500 ft AGL
  (below FL600): Mode-C veil or TMZ → ARC-d, controlled → ARC-d, uncontrolled over urban
  → ARC-c, uncontrolled over rural → ARC-c; below 500 ft AGL: Mode-C veil or TMZ → ARC-c,
  controlled → ARC-c, uncontrolled over urban → ARC-c, uncontrolled over rural → ARC-b.
- Table 7 (SAIL), columns residual ARC a b c d: ≤2 I II IV VI; 3 II II IV VI;
  4 III III IV VI; 5 IV IV IV VI; 6 V V V VI; 7 VI VI VI VI; >7 "Category C (Certified)".
- Table 8 (1 m UA, < 25 m/s, sheltering applicable): SAIL I & II High / Medium / Low
  for assemblies > 400k / 40k to 400k / < 40k; III Medium / Low / Low; IV–VI Low.
- **Q:** "the distance flown in 3 minutes at maximum speed of the UA"
- **Q:** "If the distance is less than 5 km, use 5 km"
- Table 14 (OSO robustness for SAIL I to VI): copied into `sora.py` as `OSO`.
- **Q:** "NR stands for “not required”"

## Software assurance

- NASA/TM-2001-210876, "A Practical Tutorial on Modified Condition/Decision Coverage",
  Hayhurst, Veerhusen, Chilenski, Rierson, May 2001.
  <https://shemesh.larc.nasa.gov/fm/papers/Hayhurst-2001-tm210876-MCDC.pdf>
  - **Q:** "This objective, which is applicable to level A software only, requires that tests achieve modified condition/decision coverage (MC/DC)"
  - **Q:** "each condition in a decision has been shown to independently affect that decision’s outcome"
  - **Q:** "in general, a minimum of n+1 test cases for a decision with n inputs"
- RTCA, <https://www.rtca.org/do-178/>:
  - **Q:** "The current version, DO-178C, was published in 2011 and is referenced for use by FAA's Advisory Circular AC 20-115D."
- Objectives per level in DO-178C's Annex A: 71 (A), 69 (B), 62 (C), 26 (D), 0 (E);
  secondary sources (<https://en.wikipedia.org/wiki/DO-178C>, Ansys); the counts with
  independence differ between secondary sources, so the book does not quote them.

## Safety models and accidents

- J. Reason, "Human error: models and management", BMJ 2000;320:768–770,
  <https://pmc.ncbi.nlm.nih.gov/articles/PMC1117770/>
  - **Q:** "Defences, barriers, and safeguards occupy a key position in the system approach."
  - **Q:** "The holes in the defences arise for two reasons: active failures and latent conditions."
  - **Q:** "Latent conditions are the inevitable "resident pathogens" within the system."
  - **Q:** "the holes in many layers momentarily line up"
- NTSB Safety Recommendation Report ASR-19-01, "Assumptions Used in the Safety Assessment
  Process and the Effects of Multiple Alerts and Indications on Pilot Performance",
  September 2019, <https://www.ntsb.gov/investigations/AccidentReports/Reports/ASR1901.pdf>
  - **Q:** "All 189 passengers and crew on board died" (Lion Air flight 610, October 29, 2018)
  - **Q:** "All 157 passengers and crew on board died" (Ethiopian Airlines flight 302, March 10, 2019)
  - **Q:** "the airplane’s AOA value (as measured by either AOA sensor) exceeded a threshold based on Mach number"
  - **Q:** "the left AOA sensor was indicating about 20° higher than the right AOA sensor"
  - **Q:** "automatic AND stabilizer trim inputs occurred more than 20 times over the next 6 minutes"
  - **Q:** "the MCAS would command another stabilizer AND trim input after 5 seconds"
  - **Q:** "The pilot will take immediate action to reduce or eliminate increased control forces"
  - **Q:** "In all three flights, the pilot responses differed and did not match the assumptions"
- FAA, "Summary of the FAA's Review of the Boeing 737 MAX", 18 November 2020,
  <https://www.faa.gov/sites/faa.gov/files/2022-08/737_RTS_Summary.pdf> (read through a web
  search's excerpts, 18 December 2026, not the whole document): the original design let
  erroneous data from a single AOA sensor activate MCAS; the fix compares both sensors,
  activates MCAS only once per event, and adds an AOA DISAGREE alert. Boeing's page:
  <https://www.boeing.com/737-max-updates/>.
- BEA, AF 447 final report presentation, 5 July 2012,
  <https://bea.aero/fileadmin/uploads/tx_elyextendttnews/presentation.rapport.final.05juillet2012.en_04.pdf>
  - **Q:** "The temporary inconsistency between the measured speeds, following the obstruction of the Pitot probes by ice crystals"
  - **Q:** "autopilot disconnection and reconfiguration to alternate law"
  - **Q:** "The crew’s failure to diagnose the stall situation"
  - **Q:** "Lack of a clear display in the cockpit of the airspeed inconsistencies identified by the computers"
  - Occupants 228, fatalities 228, 1 June 2009: Wikipedia's infobox,
    <https://en.wikipedia.org/wiki/Air_France_Flight_447> (secondary).

## Regulation used in this chapter (Chapter 42 covers India's rules)

- 14 CFR 107.120, <https://www.law.cornell.edu/cfr/text/14/107.120>
  - **Q:** "a transfer of 11 foot-pounds of kinetic energy upon impact from a rigid object"
  - **Q:** "Does not contain any exposed rotating parts that would lacerate human skin upon impact with a human being"
- 14 CFR 107.110, <https://www.law.cornell.edu/cfr/text/14/107.110>
  - **Q:** "Weighs 0.55 pounds or less on takeoff and throughout the duration of each operation under Category 1"

## ArduPilot documentation

- <https://ardupilot.org/copter/docs/common-parachute.html>
  - **Q:** "The following must all be true for a full 1 second for automatic release to trigger:"
  - **Q:** "the roll and/or pitch angle of the vehicle is 30 degrees off from the target lean angle"
  - **Q:** "to less than 5m/s"
- <https://ardupilot.org/dev/docs/secure-firmware.html> ("Creating Tamperproof Firmware")
  - **Q:** "only firmware signed with one of the public-private key pairs will run on the autopilot"
  - **Q:** "normally up to two are allowed for your use"
- ArduPilot master branch, `ArduCopter/crash_check.cpp`, read 18 December 2026 from
  <https://raw.githubusercontent.com/ArduPilot/ardupilot/master/ArduCopter/crash_check.cpp>:
  `parachute_check()` is the same as in 4.7.3 (the `control_loss_count == 1` record and the
  `baro_alt_m >= baro_alt_start_m` reset are unchanged).

## Photograph

- USGS, "Fixed-wing unmanned aerial system deploying parachute", July 2016 (approx.),
  Dann Blackwood, USGS; "Public Domain."; caption: "The Raptor Maps, Inc. X8 fixed-wing
  unmanned aerial system deploying its parachute at the end of the second mission."
  <https://www.usgs.gov/media/images/fixed-wing-unmanned-aerial-system-deploying-parachute>

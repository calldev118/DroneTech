# Chapter 40: facts from outside sources (checked 18 December 2026)

Quotations are exact (each kept short); everything else on these pages is paraphrased in the text.

## NASA Ingenuity, Flight 6 (the chapter's story)

"Surviving an In-Flight Anomaly: What Happened on Ingenuity's Sixth Flight", NASA Science blog,
27 May 2021, written by Håvard Grip, Ingenuity Mars Helicopter Chief Pilot at JPL,
https://science.nasa.gov/blog/surviving-an-in-flight-anomaly-what-happened-on-ingenuitys-sixth-flight/

- Date: images "taken on May 22, 2021"; "the 91st Martian day, or sol".
- Purpose: "designed to expand the flight envelope and demonstrate aerial-imaging capabilities".
- Plan: "Ingenuity was commanded to climb to an altitude of 33 feet (10 meters)", then
  "translating 492 feet (150 meters) to the southwest" (at 4 m/s), then "translate 49 feet
  (15 meters) to the south while taking images toward the west", then "fly another 164 feet
  (50 meters) northeast and land."
- "Telemetry from Flight Six shows that the first 150-meter leg of the flight went off without a hitch."
- "Approximately 54 seconds into the flight, a glitch occurred in the pipeline of images"
  "being delivered by the navigation camera."
- "This glitch caused a single image to be lost" ... "all later navigation images being
  delivered with inaccurate timestamps."
- "estimates being constantly 'corrected' to account for phantom errors." "Large oscillations ensued."
- "Ingenuity began adjusting its velocity and tilting back and forth in an oscillating pattern."
- "encountered roll and pitch excursions of more than 20 degrees, large control inputs, and
  spikes in power consumption."
- "We designed Ingenuity to tolerate significant errors without becoming unstable, including
  errors in timing."
- "we stop using navigation camera images during the final phase of the descent to landing"
- "Ingenuity ignored the camera images in the final moments of flight, stopped oscillating,
  leveled its attitude, and touched down at the speed as designed."
- "land safely on the surface within approximately 16 feet (5 meters) of the intended landing location."
- "the flight uncovered a timing vulnerability that will now have to be addressed."
- "NASA now has flight data probing the outer reaches of the helicopter's performance envelope."

## NASA Ingenuity, Flight 72 (the crash investigation)

"NASA Performs First Aircraft Accident Investigation on Another World", JPL news, Dec. 11, 2024,
https://www.jpl.nasa.gov/news/nasa-performs-first-aircraft-accident-investigation-on-another-world/

- "Ingenuity Mars Helicopter's final flight on Jan. 18, 2024"
- "Designed as a technology demonstration to perform up to five experimental test flights over 30 days"
- "It operated for almost three years, performed 72 flights, and flew more than 30 times
  farther than planned while accumulating over two hours of flight time."
- "you don’t have any black boxes or eyewitnesses"
- "Data from the flight shows Ingenuity climbing to 40 feet (12 meters), hovering, and capturing images."
- "around 20 seconds after takeoff, the navigation system couldn't find enough surface features to track."
- "It initiated its descent at 19 seconds, and by 32 seconds the helicopter was" back on the surface.
- "Lack of surface texture gave the navigation system too little information to work with."
- "steep, relatively featureless sand ripples."
- "Photographs taken after the flight indicate the navigation errors created high horizontal
  velocities at touchdown."
- "the hard impact on the sand ripple's slope caused Ingenuity to pitch and roll."
- "snapping all four of them off at their weakest point" ("about a third of the way from the tip").
- "generating an excessive power demand that resulted in loss of communications."
- "Part of one of Ingenuity's rotor blades lies on the surface about 49 feet (15 meters) west of helicopter."

## ArduPilot, "Diagnosing problems using Logs"

https://ardupilot.org/copter/docs/common-diagnosing-problems-using-logs.html

- Mechanical failure: "These appear in the log as a sudden divergence in the desired roll and
  pitch vs the vehicle’s actual roll and pitch." (ATT DesRoll/Roll, DesPitch/Pitch)
- Vibration: "Vibration levels below 30m/s/s are normally acceptable." "Levels above 30m/s/s
  may have problems and levels above 60m/s/s nearly always have problems with position or
  altitude hold." (VIBE VibeX, VibeY, VibeZ)
- Compass: "Below 30% interference is acceptable." "Between 30% ~ 60% is in the grey zone
  where it might be OK." "really bad magnetic interference will show up as jumps of over 60%
  when the throttle is raised."
- GPS: "Hdop values below 1.5 are very good, values over 2.0 could indicate the GPS positions
  are not good." "The number of satellites falling below 12 is also bad."
- Power: brown-outs "can normally be recognised by the logs suddenly ending while the vehicle
  is still in the air." Board voltage (POWR Vcc): "Variations of 0.10 to 0.15 volts are normal."
- Errors: ERR messages with Subsys and ECode (full list in AP_Logger.h, checked in the source).

## UK AAIB: Velos Single Rotor, Dartmoor, 18 September 2019 (AAIB Bulletin 4/2020)

https://www.gov.uk/aaib-reports/aaib-investigation-to-velos-single-rotor-uas-registration-n-a-180919
PDF: https://assets.publishing.service.gov.uk/media/5f4519d1d3bf7f69a60dc90a/Velos_Single_Rotor__UAS_registration_na__04-20.pdf
(read with pdftotext, 18 December 2026)

- Aircraft: single-rotor UAS helicopter, two ESC-controlled motors driving a 1,950 mm rotor; mass 19.8 kg.
- "The single rotor UAS was being flown back to its landing site when it pitched up, uncommanded, and lost control."
- "had completed a 13-14 minute automated survey flight"
- "the pilot noticed that the aircraft was slowly descending, so he increased the collective input"
- "the UAS pitched up violently and then fell to the ground from approximately 30 ft agl."
- "Recorded data from the accident flight was downloaded and interpreted by the UAS manufacturer."
- "The data showed that three minutes prior to the end of the flight the left ECS malfunctioned."
  (the report's own spelling; it means the left ESC)
- "a short circuit was recorded across the batteries."
- "lasted for approximately one second and reduced the battery voltage to below their minimum operational level."
- "the right governor was demanding 100% power to maintain the required rotor speed"
- "The rotor speed then dropped below that able to sustain flight, resulting in the aircraft pitching up."
- "It was not possible to determine the cause of the ESC failure"
- telemetry monitor "was positioned behind the pilot and was not directly in his line of sight."
- Footnote: "when operating on a single motor, the load on that motor is more than double the normal load."

## UK AAIB: Malloy Aeronautics T150, South Scarle, 27 June 2023 (AAIB-29335, published Sept 2024)

https://www.gov.uk/aaib-reports/aaib-investigation-to-malloy-aeronautics-t150-uas-registration-n-slash-a
PDF: https://assets.publishing.service.gov.uk/media/66d035d50b53069322597c7b/Malloy_Aeronautics_T150_10-24.pdf

- Eight electric motors; training flight; "The geofence for the flight was 40 m high by 300 m radius"
- "the aircraft breached the upper limit of the geofence and reverted to an automated Return to Launch (RTL) flight mode."
- "The RTL automation initially commanded the aircraft to climb, which the RP instinctively counteracted by reducing the throttle."
- "the throttle input was recorded as having reduced to 2.6% from an RP input; this had no effect in RTL mode."
- "The mode then changed to loiter for approximately 600 ms before going back to stab"
- "where the throttle increased to 100% in less than 1 sec."
- "it achieved a maximum pitch of -41° and -60.9° of roll."
- "it then pitched to 85.3° with 60° of roll before descending rapidly from a height of 37 m."
- "Twelve seconds had passed from the geofence breach before the aircraft struck the ground"
- "Control of the aircraft was lost because the mode was changed at a low throttle setting"
- "The operator no longer uses the manual mode and has promoted the use of standardised phraseology"
- "The practise of cancelling the RTL in the event of the geofence breach was normalised
  behaviour to save time."
- "the operator will train RPs, when cancelling an automated flight mode, to revert to loiter
  mode thereby excluding the controller throttle setting."
- "Had the height of the geofence been set higher the initiating event would not have occurred."
- Footnote 3: "The use of a geofence will mitigate the impact of a risk and not the probability
  of occurrence."
- "Safety Recommendation 2024-106": the CAA to ensure "that any safety feature that is used to
  mitigate risks, is adequately defined in the Operational Safety Case and includes the
  necessary operational procedures."

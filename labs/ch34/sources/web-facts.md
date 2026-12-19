# Facts from the web used in Chapter 34 (checked 18 Dec 2026)

Short quotes, with where they came from. Anything not listed here and not
measured in the labs is marked ASSUMED in the text.

## A. The Orlando drone show (story, Section 34.8)
Source: NTSB Aviation Investigation Final Report DCA25LA065, "Original Publish
Date: September 15, 2026"; docket https://data.ntsb.gov/Docket?ProjectID=199458
- "Date & Time: December 21, 2024, 18:35 Local"; "Injuries: 1 Serious".
- "the light show consisted of 500 sUA launched from a small peninsula in the
  northeast corner of Lake Eola"; "operated by Sky Elements LLC"; aircraft
  "Uvify IFO".
- "Initially, about 5 aircraft were not accepting the launch data ... all 500
  aircraft were located on the network about 5 minutes before showtime."
- "the uploaded show center position was incorrect resulting in an approximate
  5-meter (16.4-ft) displacement from the intended" position.
- "the show heading had not been entered correctly and was rotated by about 7°.
  These cumulative errors resulted in crossing paths and collisions during takeoff
  with flight paths closer to spectators than intended."
- "when the show center location was updated only 498 drones were selected rather
  than 500, which resulted in 2 drones with different show center positions".
- "the show flight position being off by about 18 meters or 59 ft, which moved the
  show closer to the audience."
- "The policy for margin between the soft geofence and hard geofence had changed
  from 5 meters (about 16.4 ft) to 1 meter (3.28 ft) 12 days before the accident."
  "it was the responsibility of the RPIC to update the command laptops with the
  new margin default setting"; "The data revealed that the geofence margin had not
  been updated and was set to 5 meters (16.4 ft)"; the errors "moved the show and
  geo hard fence closer to the audience."
- The accident drone "took off at 18:34:26 and ascended to about 138 ft GPS
  altitude where it paused for about 9 seconds"; "a top speed at the point it
  violated the hard geofence of 29.9 meters per second (m/s), or 58.1 knots
  (kts), and the last recorded speed was 22.2 m/s".
- "A minor child was impacted in the face and chest by a sUA and was seriously
  injured." (The child is not named in the report and is not named in the book.)
- "about 42 were recovered by the operator"; "Five aircraft are believed to have
  impacted the lake and were not recovered."
- IFO: "weighing about 1.4 pounds without the battery"; "the battery would add an
  additional 415 grams"; "the maximum reference speed of the IFO is 60 kilometers
  per hour"; it "relies on programming and precise spatial alignment for
  deconfliction and is not equipped with collision avoidance technologies."
- "operational testing of the command laptops, wireless access points and Real
  Time Kinematics (RTK) system revealed no anomalies".
- "the operator lacked a formal requirement for independent verification of
  critical show parameters before launch."
- Probable cause: "The remote pilot-in-command's (RPIC's) failure to locate the
  drone show center position over the physical location of the sUA, which resulted
  in multiple sUA colliding during the initial lift and subsequent loss of
  control. Contributing to the accident was the RPIC's inappropriate geofence that
  was contrary to company procedures and an incorrect show heading which moved the
  show closer to the spectators. Also contributing to the accident was the
  operator's lack of show oversight which allowed for multiple individual errors
  to go undetected before show start."
- Safety actions: "Implement a paper checklist to be completed and signed by both
  pilots"; "Establish a "15-minute show-ready" rule, requiring all procedures be
  completed at least 15 minutes prior to show start"; "Maintain a minimum safety
  buffer of 155 feet between the geofence boundary and spectators"; software
  "preventing RPIC's from modifying critical flight parameters, embedding show
  coordinates directly within the show file"; "a third, path-based geofence and an
  Extended Kalman Filter failsafe that automatically disarms the sUA when" (the
  sentence continues in the report).

## B. Beating Retreat 2022 (Section 34.8, photo)
Source: The Quint, https://www.thequint.com/news/india/botlab-dynamics-beating-the-retreat
- "For the first time in India, a 1,000-drone display marked the grand finale of
  the Beating Retreat on Saturday, 29 January"; "BotLab Dynamics – the IIT Delhi
  incubated startup".
- Not used: claims that India was the fourth country to do this (not confirmed),
  and drone counts for later years (only one source found).
- Photo: Ministry of Defence, Wikimedia Commons, Government Open Data Licence –
  India (images/credits.csv).

## C. Swift, the racing drone trained by reinforcement learning (Section 34.7)
Source: E. Kaufmann et al., "Champion-level drone racing using deep reinforcement
learning", Nature 620, 982–987 (2023), doi:10.1038/s41586-023-06419-4 (open copy
PMC10468397).
- "Swift wins 5 out of 9 races against A. Vanover, 4 out of 7 races against
  T. Bitmatta and 6 out of 9 races against M. Schaepper."
- Its fastest race time had "a lead of half a second over the best time clocked by
  a human pilot (A. Vanover)".
- Track: "seven square gates arranged in a volume of 30 × 30 × 8 m, forming a lap
  of 75 m in length".
- "Human pilots are also robust to changes in environmental conditions, such as
  illumination"; "Swift was not trained to recover after a crash."
- Latency "40 ms for Swift versus an average of 220 ms" for the humans.

## D. India's UTM framework (Section 34.9)
Source: Ministry of Civil Aviation, "National Unmanned Aircraft System Traffic
Management (UTM) Policy Framework", 24 Oct 2021 (copy read at suasnews.com; the
ministry's site refused the download and DigitalSky's certificate had expired).
- It "defines the architecture and mechanism for traffic management of unmanned
  aircraft in Very Low Level (VLL) airspace up to 1000 feet above ground level."
- A UTM service provider (UTMSP) is "primarily responsible for segregating,
  separating and managing unmanned aircraft traffic in the airspace allocated to"
  it.
- Services: 4.7 Strategic Deconfliction (before flight, from flight intent),
  4.8 Dynamic Deconfliction ("real-time location information"), 4.9 Conformance
  Monitoring.
- Remote identification by broadcast: "less than 100 metres due to conventional
  WiFi and Bluetooth standards"; also by network.
- The remote pilot's duties include "giving way to manned aircraft".
- 4.7: "This service shall use the flight intent of an unmanned aircraft and
  facilitate the static separation of such unmanned aircraft in respect of manned
  aircraft, unmanned aircraft and other airspace constraints."
- 5.1: "Passive Participation: Involves sharing of flight intents which may be
  utilised by participating stakeholders during the flight planning stage. Active
  Participation: Involves the sharing of flight intent and real-time telemetry of
  participating aircraft".

## E. Beyond-visual-line-of-sight rules in the USA (Section 34.9)
Sources: uavcoach.com "FAA misses Part 108 deadline"; avweb.com.
- Part 108 (BVLOS) proposed in August 2025; the final rule went to the White
  House's regulatory office (OIRA) on 10 Jul 2026; it missed the deadline of
  7 Dec 2026 and was not published as of 9 Dec 2026.

## F. Papers
- D. Mellinger and V. Kumar, "Minimum snap trajectory generation and control for
  quadrotors", ICRA 2011, pp. 2520–2525.
- M. Turpin, N. Michael and V. Kumar, "CAPT: Concurrent assignment and planning
  of trajectories for multiple robots", IJRR 33(1), 98–112, 2014,
  doi:10.1177/0278364913515307: minimise the sum of squared distances, fly
  straight lines synchronised in time. The condition that start points and goal
  points each be more than 2√2 R apart (R the robot's radius) is as stated in US
  patent 10,884,430, which describes the method; the paper itself was not read.
  Lab 34.6 checks the resulting bound (closest approach ≥ spacing / √2)
  numerically: 300 random 30-robot cases, worst ratio 0.745 against 0.707.
- M. Turpin, K. Mohta, N. Michael and V. Kumar, "Goal assignment and trajectory
  planning for large teams of interchangeable robots", Autonomous Robots 37(4),
  401–415, 2014 (the same idea among obstacles).
- P. E. Hart, N. J. Nilsson and B. Raphael, "A formal basis for the heuristic
  determination of minimum cost paths", IEEE Trans. SSC 4(2), 1968 (A*).
- E. W. Dijkstra, "A note on two problems in connexion with graphs", Numerische
  Mathematik 1, 1959.
- S. M. LaValle, "Rapidly-exploring random trees: a new tool for path planning",
  TR 98-11, Iowa State University, 1998. S. Karaman and E. Frazzoli,
  "Sampling-based algorithms for optimal motion planning", IJRR 30(7), 2011 (RRT*).
- O. Khatib, "Real-time obstacle avoidance for manipulators and mobile robots",
  IJRR 5(1), 1986 (potential fields).

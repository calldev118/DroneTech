# Chapter 38: facts taken from the web, with their sources

Quotes are copied from the documents named; anything not found is marked ASSUMED in the
labs and in the text. Read 2026-12-18.

## SVAMITVA (the opener, section 38.2)

- Press Information Bureau, Ministry of Panchayati Raj, backgrounder "Empowering Rural India
  with Legal Land Ownership: 65 Lakh SVAMITVA Property Cards Distributed", 18 January 2025
  (PDF from pib.gov.in; the release pages refuse automated readers).
  - "Launched by the Prime Minister on National Panchayati Raj Day, April 24, 2020, the
    SVAMITVA Scheme aims to drive the economic transformation of rural India by providing
    property owners in village Abadi areas with a "Record of Rights.""
  - "Utilizing advanced drone and GIS technology for land demarcation, the scheme fosters
    property monetization, facilitates access to bank loans, minimizes property disputes"
  - "e-distributed 65 lakh SVAMITVA property cards across more than 50,000 villages in 10
    states and 2 Union Territories"
  - "The absence of such documentation persisted for over seven decades"
  - "a total of 3,46,187 villages have been notified under the scheme, with drone flying
    completed in 3,17,715 villages, marking 92% achievement."
  - "property cards have been prepared for 1,53,726 villages, resulting in the issuance of
    nearly 2.25 crore property cards."
  - "A total of 67,000 sq.km of rural Abadi land has been surveyed, valued at Rs.132 lakh
    crore"
  - "employs survey-grade drones coupled with the Continuous Operating Referencing System
    (CORS) network to produce high-resolution maps swiftly and accurately"
  - Note: Wikipedia gives 24 April 2021 for the national launch (pilot phase 2020-21); the
    book follows PIB's date, as Chapter 1 does.
- Survey of India, "Large scale mapping using UAV" (seminar presentation, Vijayawada,
  September 2019, apsac.ap.gov.in).
  - "UAV/Drone Images with 5 cm or better resolution"
  - "Horizontal Accuracy requirement: +/- 10 CM or better for Urban areas & +/- 20 CM or
    better for Rural areas"
  - "Good quality Source Image of better than 5 cm GSD is ideally required for these
    accuracy requirements."
  - State table: Haryana rural 10 cm GSD, 20 cm accuracy, 1:1000; Haryana village
    laldora/abadi 5 cm, 10 cm, 1:800; urban 5 cm, 10 cm, 1:500; Maharashtra 5 cm, 12.5 cm,
    1:500; Karnataka 10 cm, 12.5 cm, 1:500; heights 20 cm (50 cm in one case).
  - "UAV OR DRONE BASED MAPPING: VTOL or Copter UAV; GSD: Less than 5 cm"; "Mapping at
    1:500 Scale"; "PPK/RTK Enabled UAV require very less GCPs"; a "National GCP Library";
    a geoid model converts GNSS heights to heights above mean sea level.
  - Outputs: orthophoto at 1:500, DEM, dense point cloud.

## Kisan drones and drone spraying (section 38.1)

- PIB factsheet "Kisan Drones" (Ministry of Agriculture and Farmers Welfare), 11 March 2022,
  https://static.pib.gov.in/WriteReadData/specificdocs/documents/2022/mar/doc202231124201.pdf
  - "On 19 February 2022, Prime Minister Narendra Modi launched Kisan Drones at 100 places
    across the country."
  - Budget 2022-23: "the use of 'Kisan Drones' will be promoted for crop assessment,
    digitization of land records, spraying of insecticides, and nutrients."
  - "At least 10 times more area can be sprayed per day per drone as compared to the
    traditional knapsack sprayers."
  - "80-90 per cent of water can be saved in comparison to traditional spraying methods
    (depending on the sprayer system of the drone)."
  - SMAM grants: "upto 100 per cent of the cost of agriculture drone or Rs. 10 lakh,
    whichever is less" for FMTTIs, ICAR institutes, KVKs and SAUs; FPOs "up to 75 per
    cent"; "40 per cent of the basic cost of drone and its attachments or Rs. 4 lakh,
    whichever is less" for existing CHCs; agriculture graduates "50 per cent ... or up to
    Rs. 5 lakhs"; "contingency expenditure of Rs. 6000 per hectare" for hired drones,
    "Rs. 3000 per hectare" for owned ones.
- Ministry of Agriculture and Farmers Welfare, "Standard Operating Procedure (SOP) for use
  of Drone Application with Pesticides for Crop Protection and for Spraying Soil & Crop
  Nutrients in Agricultural, Forestry, Non-Cropped Areas, etc." (PDF dated 15 December 2021,
  https://static.pib.gov.in/writereaddata/userfiles/sop_drone_application.pdf; the text is
  drawn as outlines, read from the page images, pages 06 to 10 of Section A).
  - 4.1 xv: "Do not spray pesticides near water sources (less than 100 m from target area)
    to avoid polluting water sources."
  - 4.1 xvi: the public notified "at least twenty-four hours in advance through a written
    intimation" to the Gram Panchayat and Panchayat Samiti and the Agriculture Officer.
  - 4.1 ix: "No alcoholic drinks should be consumed within 8 hours preceding operation."
  - 4.1 x: "Calibrate drone spray system to ensure nozzle output and accurate application
    of labelled rates."
  - 4.1 xiv: "Set up the least buffer zone (as specified by DGCA/ CIB&RC) between drone
    treatment and the non-target crop."
  - 4.2 iv: "Confirm the flying route was reasonable to minimize turn around."
  - 4.2 v: "Operation team shall always stay at the downwind end of the field and backlight
    direction."
  - 4.2 vi: "Spray with pure water first to test operation for at least 5 minutes"
  - 4.2 viii: "Adopt proper pressure for optimized droplet spectrum (>100um)."
  - 4.2 xiv: "Do not spray during active bee foraging period of the day."
  - 4.2 xvi: "Use anti-drift nozzle to decrease drift to human and environment."
  - 4.3 ii: "Triple rinse of empty container is mandatory."
  - 5.1 ii: "The drone must have capability to handle variable payload (depleting tank)."
    "the spray swath is continuous when sprayed from the minimum permitted height"
  - 5.1 iii: "accurate altitude sensor to ensure desired height above the crop is
    maintained throughout the spraying mission."
  - 5.1 iv: "The GPS accuracy of the drone and accuracy of the map shall be characterized
    and the same shall be utilized to define the safety/buffer margin while creating the
    geo-fencing around the field or obstacles."
  - 5.1 v: "The drone spray system must support variable flow control to ensure uniform
    dispensing of the payload."
  - 5.1 vi: "The drone must have necessary fail-safes including Return to Home (RTH) on
    empty tank and auto mission restart from the point RTH was engaged."
  - 5.2 i: "Only Central Insecticides Board and Registration Committee (CIB&RC) approved
    Pesticides/Insecticides shall be used."
  - 5.4: "Only DGCA certified pilots shall be permitted to fly the agri drones."; a training
    module "devised by NIPHM, Hyderabad".
  - 5.5 Drift management: "Majority of land holdings are small and there are possibilities
    of spray drift to the nearby crop fields"; "apart from wind limitation": "Spray height
    above crop canopy", "Speed of the drone", "Suitable nozzles and droplet size", "A buffer
    zone can be demarcated (geo fenced)".
  - 7: spray monitoring data submitted "with in seven days of application".
  - Not in the SOP: numerical wind, height, speed or buffer limits (left to CIB&RC labels).

## Delivery and BVLOS in India (section 38.4)

- Press Information Bureau, Ministry of Civil Aviation, "Telangana Government granted
  exemption to conduct Beyond Visual Line of Sight (BVLOS) experimental flights of drones",
  7 May 2021, https://pib.gov.in/PressReleasePage.aspx?PRID=1716884
  - "The Ministry of Civil Aviation (MoCA) & Directorate General of Civil Aviation
    (DGCA)have granted conditional exemption to the Government of Telangana for conducting
    experimental Beyond Visual Line of Sight (BVLOS) drone flights for delivery of
    vaccines."
  - "Last month, the Government of Telangana was granted conditional exemption for
    conducting experimental delivery of Covid-19 vaccines within Visual Line of Sight
    (VLOS) Range using drones."
  - "Earlier this month, 20 consortia were also granted permission to conduct Beyond
    Visual Line of Sight (BVLOS) experimental flights of drones."
  - "BVLOS trials will help create the regulatory framework for drone deliveries"
- ICMR i-Drone, 4 October 2021, Bishnupur to Karang island (Loktak Lake, Manipur), about
  15 km in about 15 minutes: as in Chapter 1 (book/chapters/ch01.typ, Section 1.2).
- Zipline: Chapter 36's notes (labs/ch36/sources/web-facts.md), IEEE Spectrum, 2019.

## Search theory (section 38.5)

- B. O. Koopman, "Search and Screening", Operations Evaluation Group Report No. 56,
  Office of the Chief of Naval Operations, Washington, 1946 (the sweep width, the lateral
  range curve, POD = 1 - exp(-C) for random search).
- L. D. Stone, "Theory of Optimal Search", Academic Press, 1975 (allocating effort by
  equalising the marginal gain in POS).
- IAMSAR Manual (IMO and ICAO), Volume II, Mission Co-ordination: uses sweep width,
  coverage factor, POA, POD and POS; the text says only that Koopman's work underlies it.
- Nepal earthquake of 25 April 2015: the Commons photo's description (section 38.5, Figure
  38.2 e): a member of "Serve On" holds a drone "used to help identify areas that are
  worst-hit by the earthquake in Nepal. The group have joined up with the UK's
  International Search and Rescue (UKISAR) team"; taken near Chautara (Flickr, DFID, CC BY
  2.0).

## Light shows (section 38.7)

- Beating Retreat, 29 January 2022, 1,000 drones by BotLab Dynamics: Chapter 34's notes
  (labs/ch34/sources/web-facts.md, part B).
- Orlando, Lake Eola, 21 December 2024: NTSB report DCA25LA065, Chapter 34's notes, part A.

## Photos (Figure 38.1 and Figure 38.2)

All from Wikimedia Commons; authors and licences are in images/credits.csv.
- Opener: Ministry of Panchayati Raj tableau on SVAMITVA, 77th Republic Day Parade, 2026
  (Press Information Bureau, GODL-India).
- (a) Agricultural drone spraying on paddy field (Shreesha Sharma, CC BY-SA 4.0), cropped.
- (b) Orthomosaic of Red Rocks by DroneMapper and Falcon UAV, Colorado, 17 January 2013,
  6.6 cm GSD (Stoermerjp, CC BY-SA 3.0), cropped.
- (c) Drone view of a bridge during an inspection (FedericaGaspari, CC BY-SA 4.0).
- (d) Zipline package drop (Roksenhorn, CC BY-SA 4.0).
- (e) Drone surveillance helps search and rescue in Nepal (DFID, CC BY 2.0).
- (f) Hungarian Parliament drone show with horse archer, Budapest, 19 August 2024
  rehearsal (Envagyokabela, CC BY-SA 4.0), cropped.

## Namo Drone Didi (section 38.9)

- Press Information Bureau, Ministry of Agriculture and Farmers Welfare, "Operational
  Guidelines of Central Sector Scheme "NAMO DRONE DIDI"", 1 November 2024,
  https://pib.gov.in/PressReleasePage.aspx?PRID=2070029
  - "providing Drones to the Women Self Help Groups (SHGs) under DAY-NRLM, with an outlay
    of Rs. 1261 Crores"
  - "The scheme aims to provide drones to 14500 selected Women SHGs during the period from
    2024-25 to 2025-2026 for providing rental services to farmers for agriculture purpose"
  - "a Central Financial Assistance @ 80% of the cost of drone and accessories/ancillary
    charges up to a maximum of ₹ 8.0 lakhs will be provided to the women SHGs for purchase
    of drones as a package."
  - Lab 38.1's Rs 10 lakh drone with an 80 % subsidy (Rs 8 lakh) sits exactly at the cap.

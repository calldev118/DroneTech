Web sources for Chapter 32, checked 17 December 2026. Each fact has its URL and the
words of the page (quoted, in short fragments), so the book's claims can be checked
again. Facts that the pages did not give are listed at the end; the chapter does not use
them, or marks its own choice as ASSUMED.

## A. Ingenuity's last flight (Flight 72, 18 January 2024)

Source: NASA Jet Propulsion Laboratory, "NASA Performs First Aircraft Accident
Investigation on Another World", Dec. 11, 2024.
https://www.jpl.nasa.gov/news/nasa-performs-first-aircraft-accident-investigation-on-another-world/

| Fact | Quote |
|---|---|
| date | "final flight on Jan. 18, 2024" |
| the terrain | "filled with steep, relatively featureless sand ripples" |
| what failed | "the navigation system couldn't find enough surface features to track" |
| when | "around 20 seconds after takeoff" (the sentence opens "Data sent down during Flight 72 shows that,") |
| why | "Lack of surface texture gave the navigation system too little information to work with." |
| timeline | "It initiated its descent at 19 seconds, and by 32 seconds the helicopter was" back on the surface |
| touchdown | "the navigation errors created high horizontal velocities at touchdown" |
| the damage | "the hard impact on the sand ripple's slope caused Ingenuity to pitch and roll"; the blades snapped, "snapping all four of them off at their weakest point", "about a third of the way from the tip" |
| design terrain | the vision system was designed for a "downward-looking camera" over "well-textured (pebbly) but flat terrain" |
| purpose | "designed to track visual features on the surface" |
| totals | "performed 72 flights"; "flew more than 30 times farther than planned"; "accumulating over two hours of flight time" |
| camera | caption: "used its black-and-white navigation camera" |

Source: NASA Science, Ingenuity Mars Helicopter mission page ("5 Things to Know").
https://science.nasa.gov/mission/mars-2020-perseverance/ingenuity-mars-helicopter/

| Fact | Quote |
|---|---|
| totals | "Completed 128.8 flying minutes, covering 10.5 miles (17.0 kilometers)" |

## B. How Ingenuity navigated, and Flight 6 (22 May 2021)

Source: Håvard Grip (Ingenuity Mars Helicopter Chief Pilot, JPL), "Surviving an In-Flight
Anomaly: What Happened on Ingenuity's Sixth Flight", NASA Science blog, May 27, 2021.
https://science.nasa.gov/blog/surviving-an-in-flight-anomaly-what-happened-on-ingenuitys-sixth-flight/

| Fact | Quote |
|---|---|
| IMU | "The IMU measures Ingenuity's accelerations and rotational rates." |
| camera rate | "the downward-looking navcams takes 30 pictures a second of the Martian surface" |
| what it tracks | "surface features that it can recognize from previous images taken moments before (typically due to color variations and protuberances like rocks and sand ripples)" |
| correction | "the difference between the predicted and actual locations of these features" |
| the glitch | "a glitch occurred in the pipeline of images being delivered by the navigation camera" ("Approximately 54 seconds into the flight") |
| one image lost | "This glitch caused a single image to be lost" |
| the real problem | "all later navigation images being delivered with inaccurate timestamps" |
| result | "Large oscillations ensued."; "roll and pitch excursions of more than 20 degrees"; "spikes in power consumption" |
| landing | "within approximately 16 feet (5 meters) of the intended landing location" |

Chapter 30 tells the Flight 6 story in full; Chapter 32 refers back to it.

## C. Photographs used (Wikimedia Commons descriptions)

| File | Description on Commons |
|---|---|
| PIA26243 (images/ch32/ingenuity-blade.jpg) | "After its 72nd flight on Jan. 18, 2024, NASA's Ingenuity Mars Helicopter captured this color image showing the shadow of a rotor blade damaged during a rough landing." |
| Ingenuity's First Black-and-White Image From the Air (images/ch32/ingenuity-navcam.jpg) | taken "while hovering over the Martian surface on April 19, 2021"; "It used its navigation camera, which autonomously tracks the ground during flight." |
| TaggedCamponotus1 (images/ch32/aruco-ants.jpg) | "Camponotus workers tagged with fiducial markers" (2016) |
| Visual SLAM ORB-SLAM2 (images/ch32/orbslam2.jpg) | a modified ORB-SLAM2 on images of the campus of the Universidad Austral, Argentina: the wide-angle black-and-white camera image, the undistorted colour image and the point cloud of the SLAM map (2017) |
| Rettern Orthophoto (images/ch32/ground-village.jpg) | "Orthophoto of Rettern" (2025); used in the labs as ground texture, scale 10 cm per pixel ASSUMED |
| Thar Desert, India, Shifting sand dunes (images/ch32/thar-ripples.jpg) | used in the labs as sand texture, ripples about 15 cm apart ASSUMED |

## D. Cameras

Source: Raspberry Pi Documentation, "Camera Module hardware", table "Raspberry Pi
camera hardware specifications". https://www.raspberrypi.com/documentation/accessories/camera.html

| | Camera Module 3 | Camera Module 3 Wide | Global Shutter Camera |
|---|---|---|---|
| sensor | "Sony IMX708" | "Sony IMX708" | "Sony IMX296" |
| resolution | "4608 × 2592 pixels" | same | "1456 × 1088 pixels" |
| pixel | "1.4 µm × 1.4 µm" | same | "3.45 µm × 3.45 µm" |
| focal length | "4.74 mm" | "2.75 mm" | "Depends on lens" |
| HFOV / VFOV | "66 degrees" / "41 degrees" | "102 degrees" / "67 degrees" | "Depends on lens" |
| video | "2304 × 1296p56, 2304 × 1296p30 HDR, 1536 × 864p120" | same | "1456 × 1088p60" |
| shutter | (not stated in the table) | (not stated) | "Uses a global shutter mechanism." |

RD-2's lens (3.2 mm M12) and its distortion are the book's choices, marked ASSUMED in
labs/ch32/camera.py.

Source: Luxonis documentation, "OAK-D Lite". https://docs.luxonis.com/hardware/products/OAK-D%20Lite

| Fact | Quote |
|---|---|
| baseline | "This OAK camera has a baseline of 7.5 cm (75 mm) - the distance between the left and the right stereo camera." |
| range | "Ideal range: ~80cm - 12m" |
| minimum | MinZ "~20cm (400P + extended disp)", "~40cm (400P OR 800P + extended)", "~80cm (800P)" |

## Not found, not used

- Ingenuity's navigation camera resolution, its laser altimeter's model, and a statement
  that the vision system assumed flat ground: not on the pages read. The chapter says only
  what the pages say ("downward-looking", "black-and-white", 30 pictures a second,
  "well-textured (pebbly) but flat terrain").
- Intel RealSense D435 baseline and range: the datasheet was not read; the chapter uses
  the OAK-D Lite's numbers (Chapter 18 already showed the D435's photograph).

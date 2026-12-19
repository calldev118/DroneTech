# Dataset card: simulated thermal solar-plant faults (Lab 33.3)

- **What:** 8-bit thermal pictures, 640 x 512, fixed span 20 to 80 deg C
  (0.235 deg C per level), from 20 to 35 m above
  simulated fixed-tilt plants (labs/ch33/thermal.py). Not real pictures.
- **Labels:** boxes of two classes, "hot cell" (one half-cell 4 to 30 deg C hotter)
  and "substring" (a third of a module 3 to 8 deg C hotter). Boxes less than half
  inside the picture are marked as ignore regions.
- **Size:** train 480 pictures from 8 plants, 1861 hot cells and
  466 substrings; val, same, testA, fewB and testB as in dataset.json.
- **Split:** by plant, so no fault is seen in both training and testing, except in
  the "same" split, which exists to show what a leaky split reports.
- **Known gaps:** one camera, no wind or clouds, flat tables at ground level,
  faults ten times commoner than in a real plant, no hot junction boxes, no
  cracked glass, no vegetation shading. Style B is the only other kind of site.
- **Intended use:** learning; not for judging any real plant.

# RD-2 watch (Chapter 26): where the drone would stop, and whether its
# rangefinder agrees with the estimated height.

uint64 timestamp      # time since system start (microseconds)

float32 dist_home     # horizontal distance from home (m)
float32 v_out         # speed away from home (m/s, negative = towards home)
float32 stop_dist     # distance from home where RD-2 would stop if it braked now (m)
float32 margin        # horizontal limit minus stop_dist (m, negative = would cross)

float32 rng           # rangefinder distance, tilt-corrected (m), NaN if none
float32 height        # estimated height above the take-off point (m)
float32 rng_err       # rng - height (m), NaN if not compared

uint8 flags           # see FLAG_*
uint8 FLAG_STOP_OVER = 1        # stop point beyond the horizontal limit
uint8 FLAG_RNG_DISAGREE = 2     # rangefinder and height differ by more than RD2_RNG_TOL
uint8 FLAG_RNG_STALE = 4        # no rangefinder reading for 0.5 s

uint32 rng_rejects    # readings the module did not compare (out of range or stale)

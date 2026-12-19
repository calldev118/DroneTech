# RD-2 flight-test cards (Lab 40.1)

## T1: First hover

*Why:* Does RD-2 hover as the models say, before it goes higher?

*Before:* Ch 39 bench card signed (motor order, directions, failsafes); wind below 5 m/s, battery at least 16.4 V, area clear 30 m around

*Set-up:* AltHold (Guided in SITL); 2 m; MOT_HOVER_LEARN 2

*Steps:* take off to 2 m; hold 20 s hands-off; land

| Prediction | Value | Band | Measured | Pass? |
|---|---|---|---|---|
| hover throttle | 0.42 | +/- 0.06 | | |
| hover power W | 218.1 | +/- 21.8 | | |
| attitude noise deg | 0 | +/- 1 | | |

*Go on to the next card if:* VIBE below 30 m/s/s; no ERR message; every prediction met

*Stop at once if:* any oscillation you can see or hear; drift you cannot correct

*Record:* CTUN.ThO, CTUN.ThH, BAT.Volt, BAT.Curr, VIBE, ATT

## T2: Mode tests

*Why:* Does every mode RD-2 relies on behave?

*Before:* T1 passed

*Set-up:* 10 m; Loiter, AltHold, Brake, RTL, Land

*Steps:* Loiter 15 s, sticks centred; AltHold 10 s; Brake from 5 m/s; RTL from 100 m; Land

| Prediction | Value | Band | Measured | Pass? |
|---|---|---|---|---|
| Loiter drift m | 0 | +/- 1 | | |
| AltHold height error m | 0 | +/- 0.5 | | |
| Brake stop distance m | 2.21 | +/- 1.5 | | |
| RTL landing error m | 0 | +/- 2 | | |

*Go on to the next card if:* each mode entered on the first request; each prediction met

*Stop at once if:* any mode that does not engage; a climb or a descent you did not ask for

*Record:* MODE, NTUN or PSCN, CTUN

## T3: Speed envelope expansion

*Why:* How fast can RD-2 fly level, one small step at a time?

*Before:* T2 passed; wind below 3 m/s (the lean must be RD-2's, not the wind's)

*Set-up:* 10 m; Guided velocity legs into a clear 150 m lane

*Steps:* 4 m/s for 10 s; 6 m/s for 10 s; 8 m/s for 10 s; 10 m/s for 10 s; 12 m/s for 10 s

| Prediction | Value | Band | Measured | Pass? |
|---|---|---|---|---|
| lean at 4 m/s deg | 2.51 | +/- 1 | | |
| lean at 6 m/s deg | 4.25 | +/- 1.28 | | |
| lean at 8 m/s deg | 6.32 | +/- 1.9 | | |
| lean at 10 m/s deg | 8.69 | +/- 2.61 | | |
| lean at 12 m/s deg | 11.36 | +/- 3.41 | | |

*Go on to the next card if:* lean within the prediction's band; lean below 25 deg (R34's 30 deg less a 5 deg margin); no motor above 0.8 of its full thrust

*Stop at once if:* a step that misses its prediction: stop, find out why, re-predict

*Record:* ATT.Pitch, RCOU, BAT, GPS.Spd

## T4: Navigation accuracy

*Why:* Does RD-2 fly the lines a survey needs?

*Before:* T3 passed at 10 m/s or more

*Set-up:* 30 m; a 100 m square at 8 m/s

*Steps:* fly the square once

| Prediction | Value | Band | Measured | Pass? |
|---|---|---|---|---|
| cross-track rms m | 0 | +/- 1 | | |
| cross-track p95 m | 0 | +/- 2 | | |

*Go on to the next card if:* every prediction met

*Stop at once if:* leaving the planned area by more than 10 m

*Record:* POS, GPS, NTUN

## T5: Wind

*Why:* R5 and R35: hold position in 8 m/s wind

*Before:* T4 passed; a forecast of 7 to 9 m/s (SITL: SIM_WIND_SPD 8, turbulence 2)

*Set-up:* 10 m; Loiter

*Steps:* Loiter 30 s; fly 100 m upwind and back at 5 m/s

| Prediction | Value | Band | Measured | Pass? |
|---|---|---|---|---|
| hold error p95 m | 0 | +/- 2 | | |
| mean lean deg | 6.32 | +/- 2 | | |
| highest motor thrust share | 0.45 | +/- 0.1 | | |

*Go on to the next card if:* lean at most 10 deg (R35); no motor above 0.6 of its full thrust (40 % in reserve, R35)

*Stop at once if:* lean over 20 deg; position error over 5 m

*Record:* ATT, RCOU, XKF2 wind estimate

## T6: Payload

*Why:* Carry 200 g more and see what it costs

*Before:* T5 passed

*Set-up:* payload 200 g at the CG; 10 m hover

*Steps:* hover 20 s

| Prediction | Value | Band | Measured | Pass? |
|---|---|---|---|---|
| hover power W | 253.5 | +/- 25.3 | | |
| hover throttle | 0.464 | +/- 0.06 | | |

*Go on to the next card if:* every prediction met; no motor above 0.6 of its full thrust

*Stop at once if:* as T1

*Record:* CTUN, BAT, RCOU

## T7: Endurance (build-up)

*Why:* R3: hover endurance with payload at least 18 min

*Before:* T6 passed; a fully charged, healthy pack (R64)

*Set-up:* 10 m hover; first 10 min only, then land and extrapolate; the full run only if the extrapolation says the reserve will hold

*Steps:* hover 10 min; land; read mAh used; predict; then fly to the 20 % warning

| Prediction | Value | Band | Measured | Pass? |
|---|---|---|---|---|
| minutes to 20 % reserve | 26.6 | +/- 2.66 | | |

*Go on to the next card if:* at least 18 min (R3); the extrapolation within 5 % of the full run

*Stop at once if:* any cell below 3.3 V under load; a pack warmer than 50 deg C

*Record:* BAT.CurrTot, BAT.Volt, BAT.Temp

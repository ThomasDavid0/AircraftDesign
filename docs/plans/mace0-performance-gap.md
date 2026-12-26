---
state: needs-decision
code: branch
next: "User: merge as an option (recommended: no default changes); MACE2's own flights then settle which prop model it uses"
updated: 2026-12-26
where: "branch claude/project-thread-s9163z"
---

# Accounting for MACE0's performance gap

MACE0 used about 1.37 times the predicted battery power
([propulsion-model.md](propulsion-model.md), "The MACE0 gap"). The user asked on
2026-12-26 for a way to account for it from the flight data, as the props and motors are not
known and there is no good public data for them.

All figures here come from `docs/review_scripts/prop_light_load.py`, which uses UIUC's propeller
wind-tunnel tests, APC's tables, the committed sweeps and the published figures of the
flight-fitted model. None of the figures come from the flight logs; "Result on the logs" below says what those showed.

There is good public data for the props after all: UIUC tested the Aero-Naut CAM folding range, the
12x6 included, and the APC E range (<https://m-selig.ae.illinois.edu/props/propDB.html>). The motors are still unknown.

## Where the gap comes from

Roughly half of it is explained without fitting anything. `MomentumPropeller` takes a fixed 0.80 of
the ideal efficiency. MACE0's two 12x6 props make 1-4 N each in level flight, a loading
T / (rho V^2 D^2) of about 0.06, where the measured CAM 12x6 has an efficiency of about 0.63, not 0.77.
The blades' drag goes with rpm cubed whatever the thrust, so a prop too big for its thrust wastes
power there. That was missing, and so were the electronics and the motors' losses at part load.

Level flight at sea level, battery power (W), with the predicted drag:

| V (m/s) | Today's model | With the prop's light-load loss | + 12 W electronics and part-load motor (range of plausible motors) | Flight-fitted model |
| ---: | ---: | ---: | ---: | ---: |
| 12 | 55 | 65 | 85 (77-93) | 105 |
| 14 | 78 | 90 | 111 (102-121) | 130 |
| 16 | 110 | 126 | 147 (135-160) | 165 |
| 18 | 151 | 169 | 190 (176-206) | 210 |
| 20 | 202 | 221 | 243 (226-263) | 266 |
| 22 | 263 | 284 | 306 (285-331) | 335 |

That closes 60-67% of the gap; with the lower drag fitted to the folded-prop glides it is 38-48%.
What is left, as one factor on propulsion power (0.85 motor, electronics apart), is
**1.15-1.2 with the predicted drag and 1.4-1.5 with the glide drag at 16-22 m/s**, and more below that. Which of
the two depends mostly on the airspeed scale (3-7%, unexplained). About 1.07 of the factor is the part-load motor above;
the rest could be worse motors, the props' slipstream over the pod and wing, or the current sensors.

This assumes the props are 12x6 and like the tested ones. The motors are a guessed range (I0 2-6% of rated
current, 5-15% copper loss at rated power), not data.

One lead on the airspeed scale, not checked: `mace0_model.py` takes standard-atmosphere
temperatures. Air 10 C warmer than standard makes the true airspeed 1.8% too low, so the fitted
scale comes out 1.8% too high and the glide CD about 3.5% too low. Set each log's
`LogSetup.temperature_offset` from that day's air temperature before reading much into the scale.

## The model

`PitchPropeller(diameter, pitch)`: ideal power plus blade drag at the rpm the thrust needs, with five
constants fitted to UIUC's measurements of 48 props (10-19 in, pitch / D 0.36-0.8). Power is within 7%
rms, and a prop left out of the fit is also within 7% rms, over loadings 0.015-2.2.
At the lightest loadings `MomentumPropeller` gives about 0.6 of the measured power.

APC's published tables, which `TablePropeller` uses, need about 6-14% more power than UIUC measured
for the same APC 12x6E and 16x10E at MACE0's and MACE2's loadings. [propulsion-model.md](propulsion-model.md) assumed the
opposite, that they are optimistic. Not changed here.

`PitchPropulsion` is the same as a `PerformanceModel` propulsion map, fitted to powered windows with
`propulsion_kind="pitch"`: the fitted efficiency is then the motor, ESC and make of prop, and no
longer hides the light-load loss.

## Which correction carries over to MACE2

200 made-up MACE0s with random motors, props needing 24% less to 21% more power than APC's tables, a pitch
error of up to 7%, a 10% error in the drag and noise like the flights'. The "true" props are APC's tables, which the
prop model is not fitted to. Each correction is fitted at sea level, then used to predict a MACE2
(16x10, option 1's drag) at 6000 m whose prop shares most of the same shortfall:

| Correction fitted to MACE0 | rms error, MACE2 | rms error, MACE0 at 6000 m | MACE2 at 20 m/s, predicted / true |
| --- | ---: | ---: | ---: |
| None (today) | 0.16 | 0.36 | 0.90 |
| Power multiplier | 0.36 | 0.22 | 1.38 |
| Momentum efficiency + idle power (today's hybrid) | 0.17 | 0.12 | 1.14 |
| Pitch prop, not fitted | 0.16 | 0.16 | 0.90 |
| Pitch prop, efficiency + idle power | 0.10 | 0.07 | 1.01 |
| Pitch prop, one factor + measured electronics | 0.13 | 0.11 | 1.06 |

- **Don't carry a plain power multiplier (the 1.37) over.** It is worse for MACE2 than no correction, because
  part of it is MACE0's oversized props. MACE2's are loaded 2-5 times more heavily in cruise.
- Fit the pitch prop's efficiency and idle power, and carry those over.
- Today's hybrid model is reasonable for MACE0 near the conditions it was fitted at.

For MACE2 that means the pitch prop, 12 W of electronics and the 1.15-1.5 left over from MACE0: about 1.1-1.5
times today's power in cruise at 20 m/s, and 1.0-1.35 times in the climb. The options' summary and the MACE2 models are
**not changed** here.

## Result on the logs (2026-12-26)

`mace0_model.py` was run on the user's MACE0 logs with this branch (the figures are work data and stay
local). The pitch fits match the powered windows they were fitted to as well as the momentum
fits do, but predict kenya_1's **slightly worse, not better**, by about 1%. That is
small against the airspeed scale's uncertainty there, so the logs do not separate the two models.
As agreed beforehand, the defaults therefore stay as they are. The case for
`PitchPropeller` rests on the wind-tunnel data, not on these flights.

Even with the prop's own losses taken out, the fit still wants a fixed loss when the motors run,
beyond the electronics. So part of the remainder is a constant, not a factor, which is why the gap is largest at low speed
and why efficiency plus idle power is the form to carry over.

## Next

1. MACE0 keeps the momentum hybrid. `PitchPropeller` and `propulsion_kind="pitch"` are there to use, and suit
   comparing prop sizes, where a fixed fraction of the ideal misleads.
2. MACE2's own flights replace anything carried over from MACE0. What separates drag from propulsion best, with no hardware data:
   folded-prop glides, level legs and steady climbs at the **same indicated airspeeds**. The
   extra power of a climb over level flight at one airspeed gives the efficiency from
   height and battery power alone, with neither the drag nor the airspeed scale in it.
3. Cheap on the ground, on MACE0 now: battery power with the props off at a few throttle settings (the motors' and ESCs'
   no-load loss), and the current sensors against a meter, as every measured power depends on them.

---
state: needs-check
code: branch
next: "User: run mace0_model.py where the MACE0 logs are and compare the pitch rows with the others on kenya_1; then decide whether PitchPropeller replaces MomentumPropeller"
updated: 2026-12-26
where: "branch claude/project-thread-s9163z"
---

# Accounting for MACE0's performance gap

MACE0 used about 1.37 times the predicted battery power
([propulsion-model.md](propulsion-model.md), "The MACE0 gap"). The user asked on
2026-12-26 for a way to account for it from the flight data, as the props and motors are not
known and there is no good public data for them.

All figures here come from `docs/review_scripts/prop_light_load.py`, which uses APC's tables, the
committed sweeps and the published figures of the flight-fitted model. **The flight logs were not
available, so nothing here has been fitted to them yet.**

## Where the gap comes from

Most of it is explained without fitting anything. `MomentumPropeller` takes a fixed 0.80 of the
ideal efficiency, set on APC points of 4-25 N per prop. MACE0's two 12x6 props make 1-4 N each in
level flight: a loading T / (rho V^2 D^2) of about 0.06, where APC's own 12x6E table gives an efficiency
of 0.55-0.6, not 0.77. The blades' drag goes with rpm cubed whatever the thrust, so a prop too
big for the thrust wastes most of its extra power there. That was missing.

Level flight at sea level, battery power (W), with the predicted drag:

| V (m/s) | Today's model | With the prop's light-load loss | + 12 W electronics and part-load motor (range of plausible motors) | Flight-fitted model |
| ---: | ---: | ---: | ---: | ---: |
| 12 | 55 | 73 | 93 (85-102) | 105 |
| 14 | 78 | 103 | 124 (114-135) | 130 |
| 16 | 110 | 145 | 166 (153-181) | 165 |
| 18 | 151 | 196 | 218 (202-237) | 210 |
| 20 | 202 | 258 | 281 (261-305) | 266 |
| 22 | 263 | 333 | 357 (332-386) | 335 |

With the lower drag fitted to the folded-prop glides instead, the same terms close 59-73% of the gap
and the flights are still above the model by 11-34%. So the two drag estimates bracket the answer: what is
left for real hardware being worse than APC's tables is a factor of about 1.0 to 1.3 on
propulsion power at 16-22 m/s, and more at 12-14 m/s. The logs' airspeed scale (3-7%, unexplained) is
the main reason that range is not narrower.

This assumes the props really are 12x6 and behave roughly like APC's; they are folding props, which
APC's are not. The motors are a guessed range (I0 2-6% of rated current, 5-15% copper loss at
rated power), not data.

One lead on the airspeed scale, not checked: `mace0_model.py` takes standard-atmosphere
temperatures. Air 10 C warmer than standard makes the true airspeed 1.8% too low, so the fitted
scale comes out 1.8% too high and the glide CD about 3.5% too low. Set each log's
`LogSetup.temperature_offset` from that day's air temperature before reading much into the scale.

## The model

`PitchPropeller(diameter, pitch)`: ideal power plus blade drag at the rpm the thrust needs, with four
constants fitted to the APC 12x6E, 16x10E and 21x13E tables. Within 4% rms (10% worst) of the
tables' power over loadings 0.015-2.2, where today's model is out by up to a factor of 2.7. Leaving each prop out
of the fit in turn, its power is still predicted within 5% rms, so the form carries across sizes
and heights (0-6000 m).

`PitchPropulsion` is the same as a `PerformanceModel` propulsion map, fitted to powered windows with
`propulsion_kind="pitch"`: the fitted efficiency is then the motor, ESC and make of prop, and no
longer hides the light-load loss.

## Which correction carries over to MACE2

200 made-up MACE0s with random motors, props from 5% better to 31% worse than APC, a pitch error of up to 7%, a 10%
error in the drag and noise like the flights'. Each correction is fitted at sea level, then
used to predict a MACE2 (16x10, option 1's drag) at 6000 m whose props share most of the same shortfall:

| Correction fitted to MACE0 | rms error, MACE2 | rms error, MACE0 at 6000 m | MACE2 at 20 m/s, predicted / true |
| --- | ---: | ---: | ---: |
| None (today) | 0.24 | 0.47 | 0.80 |
| Power multiplier (the 1.37) | 0.36 | 0.21 | 1.38 |
| Momentum efficiency + idle power (today's hybrid) | 0.18 | 0.12 | 1.16 |
| Pitch prop, not fitted | 0.20 | 0.15 | 0.84 |
| Pitch prop, efficiency + idle power | 0.13 | 0.07 | 0.95 |
| Pitch prop, one factor + measured electronics | 0.12 | 0.09 | 0.99 |

- **Don't carry the 1.37 over.** It is worse for MACE2 than no correction, because most of
  it is MACE0's oversized props. MACE2's are loaded 2-5 times more heavily in cruise, and there today's model is
  already within 6% of the pitch prop.
- Today's hybrid model is reasonable for MACE0 at the heights it was fitted at.
- The made-up aircraft use the APC tables the prop model was fitted to, so the errors
  of the pitch rows are on the low side (add the 5% of a prop left out of the fit). The order of the methods is the
  result, more than the figures.

For MACE2 that means the pitch prop, 12 W of electronics and a factor of 1.0-1.3: about 1.05-1.4 times today's
power in cruise at 20 m/s, and 0.95-1.3 times in the climb. The options' summary and the MACE2 models are
**not changed** here.

## Next

1. User: run `examples/solar_plane/mace0/mace0_model.py` with the logs. It now also fits
   "flight-pitch" and "hybrid-pitch" and tests them on kenya_1, which takes no part in the fit. The
   pitch models should do at least as well there, and best at 11-13 m/s, where the
   momentum fit read 1.2-1.3x low. Kenya's density is only 16% lower than the UK's, so it is a weak
   test of the height scaling.
2. If they do: use `PitchPropeller` for MACE0 and MACE2, regenerate the sweeps and summary, and
   offer the one-factor fit in `acdesign-fit` (pull request 13) once that is merged.
3. MACE2's own flights then replace MACE0's factor. What separates drag from propulsion best, with no hardware data:
   folded-prop glides, level legs and steady climbs at the **same indicated airspeeds**. The
   extra power of a climb over level flight at one airspeed gives the efficiency from
   height and battery power alone, with neither the drag nor the airspeed scale in it.
4. Cheap on the ground, on MACE0 now: battery power with the props off at a few throttle settings (the motors' and ESCs'
   no-load loss), and the current sensors against a meter, as every measured power depends on them.

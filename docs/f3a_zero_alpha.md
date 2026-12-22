# F3A box biplane: is flying at zero alpha and beta sensible?

2026-12-22. The first half sizes a new layout, with flaps only between the side wings.
The second half is the study of the first layout that led to it.

**Answer: yes for the flying.** The flaps can stay between the side wings if those move
out from 0.5 m to 0.9 m apart and the flap grows to 40% of the chord. Normal F3A loads
then need 3-14° of flap. The same change makes room for the propeller. With a light
truss behind the wing, the pusher gives up only about 0.05 m of tail arm to a tractor.

## Resized layout

![Top and front views of the resized box biplane](f3a_box_biplane.png)

Model: `examples/f3a/box_biplane.py`. Numbers: `examples/f3a/box_biplane_sizing.py`.
Battery (1.2 kg) and motor (0.62 kg) are real weights. The other weights are estimates,
with 0.12 kg for the truss, and add up to 4.66 kg. Loads are for 5.0 kg.

| | First layout | Resized |
| --- | --- | --- |
| Between the side wings (flap span) | 0.50 m | 0.90 m |
| Chord at the middle / tip | 0.30 / 0.15 m | 0.32 / 0.16 m |
| Flap, share of chord | 30% | 40% |
| Wing area, and share with flaps | 0.97 m², 31% | 1.09 m², 53% |
| Between the two wings | 0.40 m | 0.55 m |
| Side wing height, area for the pair | 0.80 m, 0.50 m² | 0.85 m, 0.52 m² |
| Box tail, width x height x chord | 0.50 x 0.50 x 0.20 m | 0.90 x 0.55 x 0.15 m |

Both as pushers, with the wing placed for the same stability margin (0.04 m, 12% of
chord) and the battery at the nose:

| | First layout | Resized |
| --- | --- | --- |
| Tail arm, CG to tail quarter chord | 1.35 m | 1.49 m |
| Pitch damping | 1 | 2.1 times |
| Flap, level at 20 / 30 m/s | 21° / 6° | 6° / 2.6° |
| Flap, 3 g at 25 m/s | none | 12° |
| Flap, 5 g at 30 m/s | none | 14° |
| Side flap, 1 g knife edge at 20 m/s | 17° | 10° |
| Roll rate, 10° of aileron at 30 m/s | 305°/s | 235°/s |

"None" means the section cannot make the lift.

**What each dimension does**, changing one at a time from the resized layout (pusher):

| Change | Flap at 3 g, 25 m/s | Flap at 5 g, 30 m/s | Tail arm |
| --- | --- | --- | --- |
| Side wings 0.60 m apart | none | none | 1.39 m |
| Side wings 0.75 m apart | 15° | 25° | 1.44 m |
| **0.90 m apart, 40% flap (chosen)** | **12°** | **14°** | **1.49 m** |
| Side wings 1.00 m apart | 10° | 12° | 1.50 m |
| 30% flap | 20° | 24° | 1.49 m |
| 50% flap | 10° | 12° | 1.49 m |
| Middle chord 0.26 m | 14° | 19° | 1.52 m |
| Middle chord 0.38 m | 11° | 12° | 1.39 m |

The tail is as wide as the side wings are apart, so that straight booms join them, and
the wider tail is where much of the extra damping comes from.

**Tail arm.** The wing is nearly as far forward as it can go: leading edge 0.15 m from
the nose, CG at 0.38 m. A tractor gets 1.54 m, with some stability margin to spare. The
pusher depends on the rear being light: **0.3 kg more in the truss costs 0.16 m of tail
arm**, down to 1.33 m. Weight behind the CG is the number to protect.

**Elevator.** The tail is again in the flap wash, so it needs about 5° of down elevator at
20 m/s and in the loops. A fixed mix of 0.3-0.4° of down elevator per degree of flap
keeps alpha within about 2° from level flight to 5 g; no fixed mix makes it zero
everywhere.

**Braking.** Opposed flaps, straight down, no propeller, ailerons not used:

| Flap angle | Side flaps only | Wing flaps only | Both |
| --- | --- | --- | --- |
| 20° | 39-42 m/s | 36-40 m/s | 29-32 m/s |
| 30° | 32-36 m/s | 28-33 m/s | 22-25 m/s |
| 40° | 27-32 m/s | 23-29 m/s | 18-22 m/s |

So about 30° on all four holds a downline near upline speed.

**Torque.** Aerodynamic hinge moment for each whole flap:

| Flap | 5 g, 30 m/s | Braking 30°, 25 m/s | Braking 40°, 30 m/s |
| --- | --- | --- | --- |
| Wing flap (0.9 m) | 1.5 N m | 1.6 N m | 2.9 N m (30 kg cm) |
| Side flap | - | 0.75 N m | 1.3 N m (14 kg cm) |

The wing flaps are best split at the middle, one servo per half, which gives about 15 kg
cm each in the worst case before any margin, much the same as a side flap.

**Stalling for snaps and spins.** In the linear model each degree of elevator trims about
5° of alpha, so there is plenty of elevator to stall the wings. The snap itself is not
modelled.

**Checks.** Finer AVL panels move the flap and elevator angles by about 2%.

# Study of the first layout

Model: `examples/f3a/box_kite.py`. Numbers: `examples/f3a/zero_alpha.py`. Flaps on the
inner 0.5 m fail here; full-span flaps work but are not wanted.

![Flap angle against load factor, and downline speed against flap angle](f3a_zero_alpha.png)

## Correction to the earlier results

The saved AVL results asked for a lift coefficient of 0.021 instead of 0.205 at 1 g and
20 m/s: weight was mass without the 9.81. The script had been fixed since but the
results had not been rerun. Flap for level flight at 20 m/s is **14.7°, not 1.5°**, and
elevator 8.0°, not 0.8°. The csv files are now rerun.

## What F3A asks for

Three logged schedules in the FlightData repo (one F23, two P23), scaled to this model
(5 kg, 0.975 m² for the two wings together):

| | |
| --- | --- |
| Median speed | 27-30 m/s |
| Median speed, uplines / downlines | 23-27 / 33-35 m/s |
| Load factor, 95% / 99% of the time below | 2.1-2.4 / 2.9-3.5 g |
| Lift coefficient, median / 95% / 99% | 0.07 / 0.21-0.27 / 0.48-0.53 |

These are ground speeds (the files have no wind), and the top 1% includes snaps, spins
and stall turns. Script: `docs/review_scripts/f3a_flight_loads.py`.

## Lift at zero alpha

Real flap angle, after correcting AVL with XFOIL. "None" means the section cannot make
the lift.

| Case | CL | Inner flaps: flap | Full span: flap | Full span: elevator |
| --- | --- | --- | --- | --- |
| Level, 15 m/s | 0.37 | none | 9° | +2.7° |
| Level, 20 m/s | 0.21 | 22° | 4.5° | +1.5° |
| Level, 30 m/s | 0.09 | 6.5° | 2° | +0.7° |
| 3 g loop, 30 m/s | 0.27 | none | 5.5° | -0.7° |
| 3 g loop, 25 m/s | 0.39 | none | 8° | -1.0° |
| 5 g loop, 30 m/s | 0.46 | none | 9.5° | -2.1° |
| 3 g loop, 20 m/s | 0.62 | none | 14-17° | -1.6° |

Positive elevator is trailing edge down.

- **Inner flaps fail for two reasons.** They cover 31% of the wing area, and their
  downwash lands on the tail, which has the same 0.5 m span and nearly the same height.
- **Full-span flaps double as ailerons.** 10° of aileron gives about 300°/s at 30 m/s,
  so lift and roll fit together inside about 20°.
- **The elevator hardly moves.** In level flight the tail needs a little down elevator;
  in a loop, pitch damping needs a little up, and the two nearly cancel. A fixed
  flap-to-elevator mix set for level flight is wrong in a loop: alpha goes to -4.5° at
  3 g and 30 m/s, and -9° at 5 g. With the elevator left at neutral, alpha stays within
  about 1.3° in level flight above 20 m/s and 2° in the loops. So put flap on the pitch
  stick and mix in little or no elevator. This covers steady flight only; the start and
  stop of a loop need a dynamic model.
- F3A does not allow sensors to drive the surfaces, so alpha cannot be held closed loop.

## Side force at zero beta

| Knife edge | Side flap | Rudder |
| --- | --- | --- |
| 1 g, 15 m/s | none | |
| 1 g, 20 m/s | 11° | 6.7° |
| 1 g, 25 m/s | 7° | 4.3° |
| 1 g, 30 m/s | 5° | 3.0° |
| 2 g, 30 m/s (knife-edge loop) | 9.5° | 5.9° |

The side wings (0.8 m tall, 0.52 m² for the pair) are big enough, with little margin
below 20 m/s. AVL shows no roll coupling, as expected from the symmetry.

## Downline braking

Opposing each pair (top flap up, bottom down; left and right side flaps opposed) adds
drag with no net lift or pitching moment. Terminal speed straight down, no propeller:

| Flap angle | Side flaps only | All four wings |
| --- | --- | --- |
| 20° | 35-38 m/s | 26-29 m/s |
| 30° | 28-32 m/s | 20-23 m/s |
| 40° | 23-28 m/s | 16-19 m/s |

About 20-30° on all four wings holds the downline at upline speed. The range is the
spread between XFOIL and an empirical flap drag fit; the clean drag area (0.025 m²) is
part assumption. A propeller brake would help. The risk this does not cover is the
wake of the braked flaps shaking the tail.

## Flap servo torque

Aerodynamic hinge moment per surface; a servo with a 1:1 linkage sees the same torque,
before any margin.

| Surface | 5 g loop or 2 g knife edge, 30 m/s | Braking 30°, 25 m/s | Braking 40°, 30 m/s |
| --- | --- | --- | --- |
| Inner flap, each wing | 0.33 N m | 0.42 N m | 0.75 N m (8 kg cm) |
| Outer flap, each | 0.36 N m | 0.50 N m | 0.87 N m (9 kg cm) |
| Side flap, each | 0.89 N m | 1.55 N m | 2.75 N m (28 kg cm) |

The model gives the side flap about 42% of the chord over its middle, not the 30% it
asks for, because `Wing.set_control` scales the fraction with chord. A true 30% would
roughly halve the torque and need more travel. Otherwise split it between two servos.

## Pusher and centre of gravity

Superseded by the resized layout, which uses the real battery and motor weights and a
much lighter rear. These weights were all guesses.

The neutral point is 0.582 m from the nose with the wing leading edge at 0.4 m. All
component masses are guesses (list in `zero_alpha.py`): 1.2 kg battery, 0.7 kg motor
and propeller, 5.0 kg in all.

| Layout | Wing leading edge | CG with battery right at the nose | Stability margin (% chord) |
| --- | --- | --- | --- |
| Pusher | 0.40 m | 0.60 m | -5% (unstable) |
| Pusher | 0.50 m | 0.64 m | 10% |
| Pusher | 0.55 m | 0.66 m | 17% |
| Tractor | 0.40 m | 0.49 m | 28%, so the battery can move back 0.17 m |

- **The pusher costs tail arm.** The motor and propeller move behind the CG, and the
  battery at the nose only just pays for it. A 15% margin needs the wing about 0.14 m
  further back, which takes about 10% off the tail arm in the 2 m length limit.
- **The propeller does not fit yet.** The side wings and fins are 0.5 m apart; 20-22
  inch propellers are 0.51-0.56 m. Booms at that spacing need to be 0.6 m or more apart.
- The drag saving is not estimated. Against it, the propeller works in the wakes of
  four wings and their flaps, which costs efficiency and may add noise (the limit is
  94 dB(A)), and the flaps lose slipstream at low speed.

## Rules that bear on it

From the FAI F3A code, 2026: 2 m span and length, 5.5 kg with batteries. Snap rolls must
show a stall break, with the fuselage clearly leaving the flight path, and a spin that
is not stalled scores zero. P-27 has one snap and one spin; F-27 has five figures with
snaps and one spin. So the model needs a second flight mode with ordinary elevator and
enough of it to stall the wings.
[F3A volume](https://cia.fai.org/sites/default/files/document/file/SC4_volume_CIAM_F3A_2026.pdf)

## Limits of this study

- NACA 0010 everywhere, as no section has been chosen. XFOIL is optimistic near stall.
- AVL is linear, with coarse panels: the inner-flap angles read 5% above the fine ones.
- No fuselage, propeller slipstream, gusts or dynamics.
- At 5.5 kg every lift flap angle and the downline speed squared go up by 10%.

## Next

1. An estimate of the truss and tail weight, which decides the tail arm.
2. A wing section, and flap tests or better polars past 15° of flap.
3. Loop entry, snaps and the braked flaps' wake on the tail: a dynamic model or a foam
   test model.

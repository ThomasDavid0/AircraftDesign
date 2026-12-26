# F3A box biplane: is flying at zero alpha and beta sensible?

2026-12-22. The first half sizes a new layout, with flaps only between the side wings.
The second half is the study of the first layout that led to it.

**Answer: yes for the flying.** With flaps only between the side wings, moving those
from 0.5 m to 0.75 m apart gives 3 g loops at 28 m/s with 13° of flap, and 3 g
knife-edge loops with 13° of side flap. Braking to 28 m/s straight down takes 20-25° on
all four. With a light truss behind the wing the pusher works.

## Chosen layout

Asked for: smaller flaps than the large layout, 3 g loops at zero alpha upright and at
zero beta in knife edge, and a downline no slower than 28 m/s. The loops are sized at
28 m/s too, so that a schedule can be flown at one speed.

![Top and front views of the chosen box biplane](f3a_box_biplane.png)

Model: `examples/f3a/box_biplane.py`. Numbers: `examples/f3a/box_biplane_sizing.py`.
Battery (1.2 kg) and motor (0.62 kg) are real weights. The other weights are estimates,
with 0.12 kg for the truss, and add up to 4.63 kg. Loads are for 5.0 kg.

| | First | **Chosen** | Large |
| --- | --- | --- | --- |
| Between the side wings (flap span) | 0.50 m | **0.75 m** | 0.90 m |
| Chord at the middle / tip | 0.30 / 0.15 m | **0.31 / 0.155 m** | 0.32 / 0.16 m |
| Flap, share of chord | 30% | **35%** | 40% |
| Area of the two wing flaps | 0.09 m² | **0.16 m²** | 0.23 m² |
| Wing area | 0.97 m² | **1.04 m²** | 1.09 m² |
| Between the two wings | 0.40 m | **0.50 m** | 0.55 m |
| Side wing height, area for the pair | 0.80 m, 0.50 m² | **0.90 m, 0.54 m²** | 0.85 m, 0.52 m² |
| Side flap, share of chord | 30% | **40%** | 30% |
| Box tail, width x height x chord | 0.50 x 0.50 x 0.20 m | **0.75 x 0.50 x 0.17 m** | 0.90 x 0.55 x 0.15 m |

All as pushers, with the wing placed for the same stability margin (0.04 m, about 13% of
chord) and the battery at the nose:

| | First | **Chosen** | Large |
| --- | --- | --- | --- |
| Flap, level at 20 m/s | 18° | **8°** | 6° |
| Flap, 3 g at 28 m/s | over 40° | **13°** | 9° |
| Flap, 3 g at 25 m/s | over 40° | **22°** | 12° |
| Side flap, 1 g knife edge at 20 m/s | 14° | **8°** | 10° |
| Side flap, 3 g at 28 m/s | 32° | **13°** | 19° |
| Side flap, 3 g at 25 m/s | over 40° | **22°** | 32° |
| Tail arm, CG to tail quarter chord | 1.35 m | **1.45 m** | 1.49 m |
| Pitch damping | 1 | **1.8 times** | 2.1 times |
| Roll rate, 10° of aileron at 30 m/s | 305°/s | **263°/s** | 237°/s |

**Margin past 3 g.** The flow starts to leave the flaps at about 15°, and the angle then
climbs fast. At 28 m/s, upright and knife edge are the same to within about 2°:

| Load factor at 28 m/s | 1 g | 2 g | 3 g | 3.5 g | 4 g | 5 g |
| --- | --- | --- | --- | --- | --- | --- |
| Flap or side flap | 4° | 8° | 13° | 16° | 25-26° | 38-39° |

So 3.5 g is the practical limit at zero alpha. Above that, or at 3 g below about 27 m/s,
it is better to let the model take some alpha.

**What each dimension does**, changing one at a time from the chosen layout (pusher),
3 g at 28 m/s:

| Change | Flap | Side flap | Tail arm |
| --- | --- | --- | --- |
| **Chosen** | **13°** | **13°** | **1.45 m** |
| Side wings 0.60 m apart | 23° | 14° | 1.39 m |
| Side wings 0.90 m apart | 10° | 13° | 1.49 m |
| 30% wing flap | 15° | 13° | 1.45 m |
| 40% wing flap | 12° | 13° | 1.45 m |
| 30% side flap | 13° | 18° | 1.45 m |
| Side wings 0.80 m tall | 13° | 15° | 1.44 m |
| Side wings 1.00 m tall | 13° | 11° | 1.45 m |
| Side wing chord up by 0.05 m | 13° | 12° | 1.45 m |

The 3 g knife-edge loop does not need bigger side wings than the first layout had, only
0.1 m more height and a 40% flap.

**Tail arm.** A tractor gets 1.53 m. The pusher depends on the rear being light: **0.3 kg
more in the truss costs 0.15 m of tail arm**, down to 1.30 m. Weight behind the CG is
the number to protect.

**Elevator.** The tail is in the flap wash, so it needs about 6° of down elevator at
20 m/s and in the loops. A fixed mix of 0.3-0.4° of down elevator per degree of flap
keeps alpha within about 2° from level flight to 5 g; no fixed mix makes it zero
everywhere. The rudder needs about 6° in the 3 g knife-edge loop.

**Braking.** Opposed flaps, straight down, no propeller, ailerons not used:

| Flap angle | Side flaps only | Wing flaps only | All four |
| --- | --- | --- | --- |
| 20° | 35-38 m/s | 40-44 m/s | 28-32 m/s |
| 25° | 31-34 m/s | 36-40 m/s | 25-28 m/s |
| 30° | 27-31 m/s | 32-37 m/s | 22-25 m/s |
| 40° | 23-28 m/s | 27-33 m/s | 18-22 m/s |

The 28 m/s downline takes 20-25° on all four, or 30-40° on the side flaps alone.

**Torque.** Aerodynamic hinge moment for each whole flap at 28 m/s, before any margin:

| Flap | 3 g loop | Braking at 25° | Braking at 40° |
| --- | --- | --- | --- |
| Wing flap (0.75 m) | 0.8 N m | 1.1 N m (11 kg cm) | 1.5 N m (15 kg cm) |
| Side flap | 1.0 N m | 1.6 N m (17 kg cm) | 2.3 N m (23 kg cm) |

**Propeller.** A 21 inch propeller (0.53 m) clears the side wings by 0.11 m each side.
It is slightly taller than the 0.50 m between the wings, so it has to sit clear behind
the flaps at full travel.

**Stalling for snaps and spins.** In the linear model each degree of elevator trims about
5° of alpha, so there is plenty of elevator to stall the wings. The snap itself is not
modelled.

**Correction.** An earlier version read missing XFOIL points as "cannot make the lift"
for some cases of the first layout. The polars now go to -12° of alpha and are extended,
on the low side, where XFOIL does not converge. Angles past about 20° rest on that
extension and are rough. "Over 40°" means more flap than the polars cover.

# Study of the first layout

Model: `examples/f3a/box_kite.py`. Numbers: `examples/f3a/zero_alpha.py`. Flaps on the
inner 0.5 m need too much travel here; full-span flaps work but are not wanted.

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

Real flap angle, after correcting AVL with XFOIL. "None" means more than 40°, where the
polars end.

| Case | CL | Inner flaps: flap | Full span: flap | Full span: elevator |
| --- | --- | --- | --- | --- |
| Level, 15 m/s | 0.37 | none | 9° | +2.7° |
| Level, 20 m/s | 0.21 | 19° | 4.5° | +1.5° |
| Level, 30 m/s | 0.09 | 6.5° | 2° | +0.7° |
| 3 g loop, 30 m/s | 0.27 | 34° | 5.5° | -0.7° |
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
| 1 g, 15 m/s | 33° | 11.8° |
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

Superseded by the chosen layout, which uses the real battery and motor weights and a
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

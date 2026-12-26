---
state: needs-check
code: main
next: "User: the as-built dimensions, mass, propulsion, battery and monitors for local/mace2/mace2_as_built.toml; set AIRSPEED_MIN and AIRSPEED_MAX to hold the card's airspeeds"
updated: 2026-12-26
where: "main, from pull requests 13 and 14"
---

# MACE2 flight-test tooling

The user, 2026-12-22: MACE2's design is fixed and it is nearly built, part way
between two of the design options; dimensions to be confirmed. The priority is
having the tools ready for the flight tests and the deployment. This is phase 4
of [the mission model plan](../plans/mission-model.md), up to the first flight.

The live tool, simulator and log reader were there, but only MACE0 and SITL had
files they could load, and fitting a model to logs was a script written for
MACE0's. Added ([flight_test.md](../flight_test.md) is the procedure):

- `mace2_as_built.toml`: every dimension, in metres. The committed one, in
  `examples/solar_plane/mace2/`, holds placeholders only; the real one is
  `local/mace2/mace2_as_built.toml` (made by `--init`), which git ignores along
  with everything made from it. `mace2_as_built.py` makes the
  predicted model and the aircraft file from it in about four seconds. Sections
  not listed in `confirmed` are named as placeholders by every tool, the live
  page included.
- `acdesign-cards`: test airspeeds with the power and glide expected at each,
  and a calibration mission.
- `acdesign-check`: the laptop, aircraft file, mission and forecast, before going out.
- `acdesign-fit`: `.bin` or `.tlog` logs against the model, and the hybrid and
  flight models fitted to them, for any aircraft file.
- `acdesign-rehearse`: made-up telemetry of the test flights, to go through the
  whole procedure at the desk.
- `examples/february/february_plan.py --aircraft --site`: the February plan for
  MACE2 at the real site, written next to the aircraft file.

## Assumed until confirmed

- The two configurations are options 1 and 2, and each placeholder is halfway between them.
- Electronics draw 12 W, as measured on MACE0; no motor power limit is modelled.
- The solar input is battery monitor 1 (BATT2) and the load monitor 0 (BATT).
- The reserve is 30%, as in the options' summary.

## Checked

- With option 1's dimensions the as-built builder gives option 1's drag and power.
- `acdesign-fit` on made-up flights of an aircraft with a known polar and
  efficiency (airspeed reading 5% low, 3.6 m/s of wind, noise) gives them back:
  CD within 3% and power within 4% at the test height, power within 6% at
  6000 m, the airspeed scale within 0.5%.
- The February mission with the placeholder MACE2 on one archived clear day (10
  February 2026) keeps at least 82% charge at the likely power, 63% with 1.5
  times the load (about MACE0's shortfall against its prediction) and 13%, below
  the reserve, with twice. One day's weather, so only a check that the tools run.
- The guide's rehearsal on a clean clone, on Linux and on Windows (GitHub Actions,
  `.github/workflows/windows.yml`): build, card, check, made-up flights, fit, and the
  live page listening and recording over UDP. The fit gives the invented aircraft
  back: drag 1.14 of 1.15, efficiency 0.50 of 0.50, airspeed scale 1.050 of 1.05.
- The Windows AVL (`avl.exe`) is an older version with other output columns; its
  model is within 0.12% of the Linux one's.

- A simulated test day in ArduPlane 4.7.3 SITL (`examples/sitl/sitl_test_day.py`): the
  calibration mission and motor-off legs flown by the autopilot at 8 kg, live telemetry at
  real time into the live page, and the `.bin` logs through `acdesign-fit`. It found the
  drag 1.15 times the model's (1.15 put in) and the airspeed scale the simulator's own
  truth gives (1.065). SITL's motor current is not a propeller's, so its propulsion
  fit says nothing about ours.
- On that day's powered flight, with 165 s of dropouts and the live tool killed and restarted
  in the air, the page ended at 84% charge, as the simulated pack did. The laptop's
  recording and the `.bin` gave the same drag, airspeed scale (1.064, 1.065) and load ratio (1.31, 1.30).
- The same day again with the review's fixes (pull request 14), and the battery changed
  while out of contact (`--swap-battery`): the page counted the new battery from full, also with
  the live tool restarted in between, and ended at the simulated pack's 94%.

The simulated day also went wrong on purpose, and these were found and fixed:

- A telemetry dropout was drawn as a straight line and counted as steady flight: with a
  fifth of the telemetry missing, it added 79 false windows to 274 and put the airspeed
  scale out by 1%. The gap is now left out of the fit, the charts and the calibration.
- With the solar monitor missing the live page stayed empty for the whole flight. It now
  goes on without it, with an alarm.
- With the monitors the wrong way round it showed a nearly full battery and nothing said why.
  The page and the fit now say so.
- An error from the first second of telemetry stayed on the page for the whole flight.
- A restarted tool lost the flight so far. With the same `--record` file it goes on from it.
- A `.tlog` through a battery change was fitted from its last flight only.
- The height before the GPS fix (sea level) counted as the lowest of the flight.

## Not checked

- `acdesign-fit` on a real aircraft's `.bin` with glides: the logs are not in the repository.
  Fitting MACE0's should give `mace0_model.py`'s hybrid model.
- The live page fed by Mission Planner itself, and `--fetch` against the forecast
  service (not reachable from where this was written).
- `february_plan.py` on Windows.

The MACE2 options' sweeps are marked stale by `mace2_options.py --check`, because
their key covers the source files; the builder's results have not changed.

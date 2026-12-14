---
state: ready
code: branch
next: "Agent: phase 2, starting with the airspeed calibration warning, then environment, battery, .waypoints, simulator and feasibility"
updated: 2026-12-14
where: "branch mission-model"
---

# Mission model: performance model, mission simulation and live telemetry

## Why

The library predicts power required from geometry (AVL, drag build-up, propeller
and motor) and measures it from MACE0 flights, but the only mission calculation
is `assess_solar_performance`: one climb, then cruise at 20 or 30 m/s with a fixed
solar wattage. We want to:

1. build a performance model of an aircraft from predictions, flight data or both;
2. fly that model through a mission to see whether the mission is feasible, and
   optimise the mission plan;
3. watch the telemetry while the real aircraft flies the mission, and use the
   model's estimates to make decisions.

## Context and timeline

- MACE0 first: it has a prediction pipeline and flight data. The flight data is
  work data and stays out of the repo (tasks/mace0-flight-data-public.md).
- ArduPilot, with Mission Planner as the ground station.
- A typical mission: climb to an altitude at a location, fly a pattern (loiter,
  survey, or a Lua script that flies a specific path), come home.
- Weather comes from forecasts for planning and from ArduPilot's own estimates
  (wind, and whatever else is logged) in flight.
- Before the new year: ArduPilot SITL and test flights on other aircraft (not
  MACE0). Around the new year: MACE2 test flights. February: the flight campaign.

So the live tool is the hard deadline (February, tried out before then), and it has
to work on aircraft that have no AVL model: the model must be fittable from flight
logs alone. Optimisation can come last.

## Shape

One fast performance model is shared by the simulator and the live tool. The
simulator and the live tool share the mission and environment code: the live tool
is the simulator started from the aircraft's current state.

### Built on PyFlightCoach

The PyFlightCoach research libraries already read ArduPilot logs and represent
flight data, so the mission work builds on them rather than beside them. The
three it uses (FlightData, ArdupilotLogReader, geometry) are git submodules in
`packages/`, installed editable under uv, so they can be improved as part of
this work; pip installs take the PyPI releases (AGENTS.md has the rules):

| Need | PyFlightCoach | Used for |
| --- | --- | --- |
| Parse `.bin` logs | `ardupilot_log_reader.Ardupilot` | `acdesign.flightlog.FlightLog` (adds a cache) |
| Signals on one time base, EKF choice, velocity filtering, IMU bias | `flightdata.Flight` | `flight_state` (adds air data: ISA density from static pressure, true airspeed) |
| Position, attitude and their rates in body, wind or track axes; lines and arcs | `flightdata.State`, `pfc-geometry` | the simulator's trajectory, the SITL and replay comparisons |
| Atmosphere and wind along a flight; wind against height | `flightdata.Environment`, `WindModelBuilder`; `geometry.Air` | the simulator's environment (with a forecast source added) |
| Airspeed vector, alpha, beta, q; body force coefficients | `flightdata.Flow`, `Coefficients` | the IMU drag check, and alpha from the IMU where there is no vane |

acdesign keeps what is specific to performance and missions: the steady windows
and energy method, the polar and propulsion fits with their ranges,
`PerformanceModel`, the battery, solar power, mission files, feasibility and the
live tool. Where a need is general flight-data handling and PyFlightCoach lacks
it (reading `.tlog` files and a live MAVLink stream into a `Flight`), it goes into
PyFlightCoach, not acdesign.

Two things to know: `flightdata` 0.3.10 needs pandas 3, which the uv environment
uses (acdesign itself also still runs on pandas 2.3), and `Environment.from_flight` takes density from the logged board
temperature, so `flight_state` does not use it for density.

```
 prediction (AVL, drag, prop/motor) ─┐
                                     ├─> PerformanceModel ──> MissionSimulator ──> feasibility, optimisation
 flight logs (fit) ──────────────────┘         │                     ▲
                                               │                     │ current state
 Mission Planner MAVLink / SITL / log replay ──> state estimator ─────┘──> dashboard
```

### 1. Performance model

A small object that is fast enough to call millions of times (no AVL inside it).
Given the flight condition (true airspeed, air density, mass, load factor or bank
angle, climb rate, sun geometry) it returns:

- battery power drawn (propulsion plus avionics), and the rpm, current and limits
  (stall margin, prop and motor in range);
- solar power in, from the cells' area, efficiency and orientation to the sun;
- sink or climb rate for a given power.

Every output has low, likely and high values, carried from the drag item ranges,
the propulsion ends and the fit's uncertainty.

Its parameters are a drag polar (CD against CL and Re, or CD0 and k with a
correction), a propulsion map (battery power against thrust and airspeed), avionics
power, mass, and the solar layout. They come from:

- **prediction**: fitting the AVL and drag build-up sweeps over airspeed, altitude
  and mass (the existing pipeline, MACE0 and MACE2);
- **flight logs**: fitting the same parameters to glides and steady powered
  segments, for any ArduPilot aircraft;
- **both**: the prediction is the prior with its range, and flight data narrows it.
  The flight-fitted part stays apart from the prediction, as `FlightCalibration`
  does now.

Models are saved to a file (parameters, source, date, which logs) so that the
simulator and the live tool load the same one.

### 2. Flight logs

ArduPilot DataFlash `.bin` logs through `ardupilot_log_reader` and
`flightdata.Flight`; Mission Planner `.tlog` files into a `Flight` too (to add, in
PyFlightCoach). Then the extraction of steady segments (glides, level powered
flight, climbs) that today happens in local scripts outside the repo. The code is
public; logs stay local. Tests use SITL logs, which are ours to publish.

### 3. Mission simulator

- **Environment**: standard atmosphere with a temperature offset, wind against
  altitude (and time), sun position and clear-sky irradiance at altitude for a
  place and time, cloud as a factor. Forecasts from a weather service (for example
  Open-Meteo: wind on pressure levels, temperature, cloud, radiation), cached to a
  file so the field laptop does not need the internet.
- **Battery**: capacity, state of charge, voltage against charge and current
  (sag), the reserve to land with, and the effect of cold if we have data.
- **Mission**: read Mission Planner `.waypoints` files (waypoints, loiter turns,
  time and unlimited, speed changes, survey grids, return to launch). Lua-scripted
  paths can't be read from the file: they are described as a pattern (duration or
  laps, speed, bank angle, height band), or flown in SITL (below).
- **Simulation**: a point-mass kinematic simulation in time steps (position,
  height, heading, airspeed, battery state), output as a `flightdata.State` with
  its `Environment`, so a simulated flight, a SITL flight and a logged flight are
  compared in one form. Turns come from the path radius and
  airspeed, the climb from the commanded rate and the power available, ground
  speed from the wind. Solar power depends on heading and bank against the sun, so
  it varies around a loiter.
- **Feasibility**: battery at landing against the reserve, the point of no return
  for each part of the mission, whether each leg can be flown (climb power, stall
  margin, ground speed into wind), with low/likely/high and later Monte Carlo over
  the model ranges and the forecast.
- **SITL cross-check**: for scripted paths and the final plan, fly the mission in
  ArduPilot SITL and run the performance model along the SITL trajectory.

### 4. Live tool

- **Input**: MAVLink over UDP from Mission Planner's MAVLink mirror, from SITL, or
  replayed from a `.tlog` or `.bin` (replay is how we build and test it), into a
  growing `flightdata.Flight` so the live state goes through the same
  `flight_state` as a log.
- **Read only**: it listens and advises; it never sends commands to the aircraft.
- **State estimate**: position, height, airspeed, wind (ArduPilot's estimate),
  battery used (integrated current, voltage), solar power in, mission progress
  (the current waypoint).
- **Forward prediction**: the simulator run from the current state over the rest
  of the mission with the current wind and the forecast: battery at landing,
  time to the turn-back point, best speed in this wind, whether the next leg is
  feasible.
- **Model against measurement**: measured power against what the model predicts
  at the same condition, with a running residual. A drift means more drag, less
  solar power or a weaker battery than planned, and the prediction can be
  recalibrated on the fly.
- **Dashboard**: a local web page on the field laptop.

### 5. Mission optimisation

Choose the airspeed for each leg, when and how high to climb (storing solar energy
as height), loiter height and radius, and launch time, against the forecast and
with a reserve on the low end. Starts from a few variables and a direct search,
since the simulator is cheap.

## Phases

| Phase | What | Done when | Target |
| --- | --- | --- | --- |
| 1 | Log reader and segment extraction; `PerformanceModel` from prediction and from logs; save and load | MACE0 model from prediction and from its logs, predicted against measured power agrees within the stated range; a model fitted from a SITL log | before the new year |
| 2 | Airspeed calibration warning (decision 10); environment (atmosphere, wind, sun), battery, `.waypoints` reader, simulator, feasibility report; the solar part of the model | A past MACE0 flight replayed: predicted battery used against actual; a SITL mission predicted against the SITL log | before the new year |
| 3 | Live tool: MAVLink input (`.tlog` and live MAVLink into a `Flight`, in FlightData), replay, state estimate, forward prediction, residuals, dashboard | Runs against SITL through Mission Planner's mirror, then on the test aircraft's flights | first version before the new year |
| 4 | MACE2: model from prediction, then fitted to the new-year test flights | MACE2 model with flight-narrowed ranges | January |
| 5 | Forecasts, Monte Carlo, optimisation, SITL cross-check for scripted paths | Plan for a February mission with its feasibility and margins | January to February |

Phases 1 to 3 are a thin slice end to end before they are made thorough: replaying
a flown flight exercises the model, the simulator and the live tool together.

Changes made in the PyFlightCoach submodules along the way are pushed to their own
repositories as each phase finishes. Before this branch merges to `main`, any that
acdesign relies on are merged and released to PyPI there and their floors raised
in `pyproject.toml`; for the February campaign that release has to land in
January at the latest, so the field laptop can install from PyPI if need be.

## Phase 1 results (2026-12-11)

Built on branch `mission-model`:

- `acdesign.flightlog`: `FlightLog` reads ArduPilot `.bin` logs with
  `ardupilot_log_reader` (the `flight` extra, rebased on PyFlightCoach
  2026-12-14), cached outside the repo (ACDESIGN_CACHE, default
  ~/.cache/acdesign). A 100-200 MB log takes 10-20 s the first time.
  `FlightLog.flight()` is the `flightdata.Flight`, with the throttle, CTUN
  airspeed and angle of attack added. `flight_state` takes the `Flight`'s
  signals onto one 10 Hz time base, with
  density from the logged static pressure and ISA temperature and true airspeed
  from the logged (equivalent) airspeed. `estimate_airspeed_scale` fits the
  pitot scale from the wind triangle. `steady_windows` cuts glides and steady
  powered flight into 8 s windows with their energy rate.
- `acdesign.performance.model.PerformanceModel`: drag polar and propulsion map
  at low/likely/high, battery power with flags (CL and Re range, stall margin,
  propulsion feasible, gliding with the motor off), vectorised (a million points
  in 0.4 s), saved as JSON.
- `acdesign.performance.fit`: `model_from_prediction` (table polar from the
  sweeps, with the profile drag's Re exponent fitted where two sweeps overlap,
  and the propulsion system tabulated), `model_from_flight` (quadratic polar
  from glides, momentum propulsion from powered windows, ends from a bootstrap),
  `compare` and `binned` for measured against model.
- `examples/solar_plane/mace0/mace0_model.py` makes the predicted model
  (committed as `mace0_predicted.json`), and the flight and hybrid models from
  the local logs (`MACE0_LOGS` in `.env`; saved to the excluded
  `flight_test_data/`). `examples/sitl/` flies a SITL calibration flight at a
  4000 m site and fits it.

MACE0, measured over model likely (sum over windows; fitted on the August glide,
September glide and August thrust logs, checked on the Kenya log at 1800 m,
density 1.03, which takes no part in the fit):

| Model | Fit glides (CD) | Fit powered (power) | Kenya powered (power) |
| --- | ---: | ---: | ---: |
| Predicted | 0.83 | 1.52 | 1.70 |
| Flight | 0.95 | 1.01 | 1.11 |
| Hybrid (predicted polar, fitted propulsion) | 0.83 | 1.00 | 1.09 |

- The predicted model is about 1.5x low in powered flight while its glide drag
  is about 17% high: the gap is the propulsion (the known MACE0 efficiency gap,
  tasks/propulsion-hardware.md). Fitted, the overall efficiency is 0.65 with
  54 W at zero thrust with the motor running, and 12 W with the motor off.
- The flight models fit the windows they were fitted to, but on Kenya they read
  1.2-1.3x low at 11-13 m/s and within the band at 15-18 m/s.
- The glide polar differs between flights more than its bootstrap band says
  (August CD0 0.0225, k 0.012; September CD0 0.016, k 0.024). The band is
  statistical only: the airspeed scale (1.03-1.07 between logs) is the largest
  systematic error, as CD goes with about the inverse cube of it.
- The 16 Kenya glide windows scatter from 0.1x to 1.9x the model and are not
  usable (likely vertical air motion).

SITL (4000 m site): glide CD from the energy balance and from the IMU forces
agree within 2% (0.079 and 0.077), and the fitted polar matches the SITL glides
within 1% in every airspeed bin. SITL's battery current is 50 A x throttle^2,
not a propulsion model, so its propulsion fit stops at the efficiency bound and
says so. It does not recover SIM_Plane's coefficients: the logged AOA is not
the simulator's angle of attack.

The model's ends take the polar end and the propulsion end together (high drag
with low efficiency), so its band is wider than the sweeps', which add the two
in quadrature: the predicted high end is +35% at 15 m/s against the sweep's +26%.

Rebased on PyFlightCoach (2026-12-14): the hand-written pymavlink reader and
signal alignment were replaced by `ardupilot_log_reader` and `flightdata.Flight`.
The SITL fit is unchanged (glide CD 0.0788 against 0.0787; the IMU check moves
from 0.0770 to 0.0780, as `Flight` removes the EKF's accelerometer bias). On
MACE0 the glide windows are the same 175, and there are 74 powered fit windows
instead of 62 and 109 Kenya windows instead of 103 (the throttle and battery
signals now come through `Flight`'s nearest-sample merge before the grid). The
ratios above move by 0.01 at most: predicted 0.83 / 1.53 / 1.71, flight 0.95 /
1.01 / 1.10, hybrid 0.83 / 1.01 / 1.09. The flight polar's likely end goes from
CD0 0.0206, k 0.0089 to 0.0203, 0.0104 and its efficiency from 0.65 to 0.64.
The predicted model (`mace0_predicted.json`) does not change.

Not in phase 1: the solar part of the model (phase 2, with the sun), reading
`.tlog` telemetry (phase 3), CLmax from flight (the flight models take the
predicted 0.63), and a weighted blend of prediction and flight beyond the
hybrid model.

## Decisions

Answered 2026-12-11:

1. **Decisions in flight**: as proposed. Battery at landing and time to turn back,
   best airspeed in the current wind, whether the next leg or script can be flown,
   and an alarm when measured power drifts from the model.
2. **Logged signals**: solar (MPPT) current, battery voltage and current, wind,
   the angle of attack vane and temperature are thought to be in the `.bin` logs,
   and probably in the telemetry too. Phase 1 checks this against a real log. The
   live tool has to cope with telemetry carrying fewer signals, at lower rates,
   than the `.bin` log.
3. **Field setup**: to be confirmed. Both have to work: the dashboard on the
   Mission Planner laptop (Windows) and on a second laptop, with no internet at
   the field.
4. **Test aircraft**: to be confirmed; its details will come. Phase 1 uses MACE0
   and SITL meanwhile.
5. **February campaign**: Chile, high up: takeoff at about 4000 m, climb to about
   6000 m. Air density is about 0.82 kg/m³ at takeoff and 0.66 at 6000 m, so
   takeoff, climb power and stall margins are all at altitude. The sun is high in
   the southern summer, and it is cold at altitude, so battery temperature
   matters. The exact site sets the forecasts.

Proposed and going ahead unless you say otherwise:

6. **Simulation fidelity**: our own kinematic simulator for planning and
   optimisation, with SITL as a cross-check for scripted paths and the final plan.
7. **New dependencies**: the PyFlightCoach libraries (`flightdata`,
   `ardupilot_log_reader`, with pymavlink) in the `flight` extra, pvlib for sun
   position and clear-sky irradiance, Plotly Dash for the dashboard. Live and
   forecast code go in an optional extra, like `examples`.
8. **Where the code lives**: `src/acdesign/flightlog/`, `src/acdesign/mission/`
   and `src/acdesign/live/` in this repo, with each aircraft's model and missions
   under `examples/`. General flight-data handling (`.tlog` and live MAVLink into
   a `Flight`) goes into PyFlightCoach (2026-12-14).
9. **Environment** (2026-12-14): the repo moves from the conda env to uv
   (Python 3.13, pandas 3), with the PyFlightCoach libraries as submodules.
10. **Phase 1 accepted** (2026-12-14): the hybrid model (predicted polar,
    propulsion fitted from flight) is the MACE0 model carried into phase 2. The
    flight fits' low/high ends stay statistical only (the bootstrap); they are
    not widened for systematic errors. Instead the code warns when the airspeed
    calibration looks off, the largest systematic error found (CD goes with
    about the inverse cube of the airspeed scale). To start with, warn when:
    - the wind-triangle scale of a log differs from 1 by more than 3% (the
      logged airspeed needs correcting; ARSPD_RATIO may be wrong);
    - the wind-triangle rms residual is above 1.5 m/s (the scale is not well
      determined: too little turning, gusty air or changing wind);
    - the logs a model is fitted to disagree on the scale by more than 3%;
    - a model is fitted without the scale having been estimated or applied.
    The warning goes through loguru and into the model's `source`, so a saved
    model says it. The live tool (phase 3) will run the same check on the
    flight in progress.

## Related items

- tasks/propulsion-hardware.md: the real MACE0 props and motors set the
  propulsion map from prediction; fitting from logs covers it meanwhile.
- tasks/mace2-mass-budget.md: the MACE2 mass for its predicted model.

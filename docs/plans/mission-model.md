---
state: needs-decision
code: none
next: "User: review the plan and answer the open decisions (in-flight decisions, logged signals, field setup, test aircraft)"
updated: 2026-12-11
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

A reader for ArduPilot DataFlash `.bin` logs and Mission Planner `.tlog` files
(pymavlink), and the extraction of steady segments (glides, level powered flight,
climbs) that today happens in local scripts outside the repo. The code is public;
logs stay local. Tests use SITL logs, which are ours to publish.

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
  height, heading, airspeed, battery state). Turns come from the path radius and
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
  replayed from a `.tlog` or `.bin` (replay is how we build and test it).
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
| 2 | Environment (atmosphere, wind, sun), battery, `.waypoints` reader, simulator, feasibility report | A past MACE0 flight replayed: predicted battery used against actual; a SITL mission predicted against the SITL log | before the new year |
| 3 | Live tool: MAVLink input, replay, state estimate, forward prediction, residuals, dashboard | Runs against SITL through Mission Planner's mirror, then on the test aircraft's flights | first version before the new year |
| 4 | MACE2: model from prediction, then fitted to the new-year test flights | MACE2 model with flight-narrowed ranges | January |
| 5 | Forecasts, Monte Carlo, optimisation, SITL cross-check for scripted paths | Plan for a February mission with its feasibility and margins | January to February |

Phases 1 to 3 are a thin slice end to end before they are made thorough: replaying
a flown flight exercises the model, the simulator and the live tool together.

## Open decisions

1. **Decisions in flight**: which ones should the live tool support? Proposed:
   battery at landing and time to turn back, best airspeed in the current wind,
   whether the next leg or script can be flown, and an alarm when measured power
   drifts from the model. Anything else (when to climb or descend, abort criteria)?
2. **Logged signals**: is solar (MPPT) current logged separately from battery
   current? Battery voltage and current, ArduPilot wind estimate, the angle of
   attack vane, outside temperature? Phase 1 depends on this.
3. **Field setup**: does the dashboard run on the Mission Planner laptop (Windows)
   or a second laptop? Internet at the field?
4. **Test aircraft**: which aircraft flies before the new year, and do we have its
   geometry, prop and motor, or only its logs?
5. **February campaign**: MACE2 only, or MACE0 too? Where (latitude, ground
   height)? That sets the sun and forecast work.
6. **Simulation fidelity**: proposed is our own kinematic simulator for planning
   and optimisation, with SITL as a cross-check for scripted paths and the final
   plan. Running everything in SITL is more faithful but slower to optimise over.
7. **New dependencies**: pymavlink (logs and MAVLink), pvlib or our own sun
   position code, and a dashboard library (proposed Plotly Dash, as plotly is
   already in). Live and forecast code could be an optional extra like `examples`.
8. **Where the code lives**: proposed `src/acdesign/flightlog/`,
   `src/acdesign/mission/` and `src/acdesign/live/` in this repo, with each
   aircraft's model and missions under `examples/`.

## Related items

- tasks/propulsion-hardware.md: the real MACE0 props and motors set the
  propulsion map from prediction; fitting from logs covers it meanwhile.
- tasks/mace2-mass-budget.md: the MACE2 mass for its predicted model.

---
state: needs-check
code: branch
next: "User: put a PyPI token that covers flightdata in the FlightData repo; then agent publishes flightdata 0.3.11 and merges pull request 9 to main. User: try the live dashboard (docs/live.md)"
updated: 2026-12-22
where: "branch claude/project-thread-j5p2ae (mission-model plus review fixes)"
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
`flightdata.Flight`; Mission Planner `.tlog` files into a `Flight` too (FlightData's
`Flight.from_tlog`, phase 3). Then the extraction of steady segments (glides, level powered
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

**Flight model refitted to the folded-prop glides (2026-12-15).** Only the last
glide flight, `mace_02_glides_crash` (September, ESC brake set), had the props
folded in the glides; on every other flight they freewheeled (the user,
2026-12-15). The flight model's polar had been fitted to all 175 glide windows,
108 of them freewheeling, so it carried part of the props' drag and its
propulsion made up for it. `mace0_model.py` now fits the polar to the 67
folded windows only (`FOLDED_GLIDE_LOGS`); the motor-off power is still the
median over every glide, and the propulsion is fitted to the same powered
windows. The predicted and hybrid models do not change, so nothing downstream
of the hybrid (phases 2-5, the February plan, the live tool) moves.

| Flight model, likely | Before | After |
| --- | ---: | ---: |
| CD0, k | 0.0203, 0.0104 | 0.0159, 0.0254 |
| Overall efficiency, idle power | 0.64, 55 W | 0.49, 48 W |
| Folded glides, measured / model CD | | 0.98 |
| Freewheeling glides, measured / model CD | | 1.14 |
| Fit powered windows, measured / model power | 1.01 | 1.00 |
| kenya_1 powered windows (check) | 1.10 | 1.06 |
| kenya_1 load charge, measured / model | 1.04 | 0.99 |

- Freewheeling props sit CD +0.0055 above the refitted polar (median over the
  108 windows, quartiles -0.003 to +0.013), in line with the flight-test
  review's 0.006-0.007. That is drag for motor-off phases with the brake not
  set; there is no item for it in the model.
- The overall efficiency of 0.49 is close to the 0.47 the flight-test review
  measured with its drag model.
- The predicted polar reads 25% above the folded glides (measured over model
  CD 0.75; 0.88 on the freewheeling ones), so the hybrid's propulsion fit
  (efficiency 0.61) makes up for a polar that is high. Total power still
  matches, but the split between drag and efficiency is off, which matters
  where they scale differently (climb against cruise, other densities). Most
  of the 25% may be the airspeed scale: September's 1.066 is from a
  wind-triangle fit in about 6 m/s of wind, and CD goes with the inverse cube
  of the scale (0.83 at 1.066). Without the scale, the drag review found the
  September glides 0.001-0.002 above the model.

**The airspeed scale, checked (2026-12-15).** From the user: the glides were
flown in alternating directions, so most airspeeds have a mirrored repeat;
the downwind legs were shorter (to stay in the airspace) and all started from
the same height, so the downwind glides are higher on average; the wind will
have varied with height and time; and the airspeed was calibrated before
these tests (ARSPD_RATIO 2.2216 in all three UK logs, ARSPD_AUTOCAL 0), so a
scale of 1 is expected. A scratch refit of the wind triangle with other wind
models (all straight flight, then glides only):

- wind constant per 60, 120 or 300 s, with or without a linear gradient with
  height: September 1.062-1.083, August 1.040-1.057. September's fitted
  gradient is 3.5 m/s per 100 m (August 0.4-1.0), and it lowers the rms
  residual but moves the scale by under 0.3%. So the downwind glides being
  higher does not explain the scale.
- a zero offset in the differential pressure instead of a ratio fits no
  better (fitted offsets -3.4 to +1.0 Pa; the boot offsets in the logs are
  -0.3 to -1.9 Pa), and the scale fitted in airspeed bands is about the same
  from 8 to 25 m/s (September 1.04-1.07, August 1.03-1.06, thrust 1.03-1.04).
  The error behaves as a ratio, not as a sensor zero.

So the wind triangle reads the airspeed 3-7% low, differently on each day,
and the cause is open. From the user: ARSPD_RATIO was set once in the test
campaign by ArduPilot's autocal in a loiter, and the pitot is on the nose of
the central pod, out of the propwash and away from the wing. So the autocal
(itself a wind-triangle estimate) and this fit disagree; a heading bias, or
the probe's static source, are left.

The notebook (`examples/solar_plane/mace0/performance_model_m.py`) takes the
scale as a choice, each log's estimate or one value for every log, and
refits the flight and hybrid models to it. With 1.00 for every log: flight
model CD0 0.0190, k 0.0227, efficiency 0.53 (against 0.0159, 0.0254, 0.49
with the estimates); hybrid efficiency 0.56 (0.61); measured over predicted
model CD 0.84 on the folded glides (0.75) and power 1.68 on the fit powered
windows (1.53); flight model on kenya_1's powered windows 1.11 (1.06).
A gradient of 3.5 m/s per 100 m also matters for the glide drag: through a
shear, the energy against the air changes by m V dW/dt, about +-5% of the
drag power at 1 m/s sink, of opposite sign upwind and downwind. Mirrored
pairs cancel it only if each direction counts equally, and the shorter
downwind legs give fewer windows.

## Phase 2 results (2026-12-14)

Built on branch `mission-model`, in `acdesign.mission` (with the `mission`
extra, pvlib) and `acdesign.performance.solar`:

- **Airspeed calibration warning** (decision 10, `flightlog.calibration`):
  `airspeed_calibration` estimates a log's scale (true over logged, relative to
  the logged airspeed even when the state already has a scale applied) and
  `check_airspeed_calibration` checks the logs a model is fitted to: scale off 1
  by more than 3%, wind-triangle rms above 1.5 m/s, logs more than 3% apart, and
  windows whose scale was not estimated or not applied (more than 0.5% from the
  estimate). `model_from_flight` takes the calibrations; the warnings go through
  loguru and into `source["airspeed_calibration"]`. All four MACE0 logs trip the
  scale check (glides 1.041, glides_crash 1.066, thrust 1.034, kenya_1 1.071), the
  three fit logs disagree by more than 3%, and kenya_1's residual is 1.81 m/s.
  The SITL log passes (1.001, 0.16 m/s). The fits do not change.
- **Environment** (`mission.environment`): `isa` (standard atmosphere with a
  temperature offset, hydrostatic pressure, as a `geometry.Air`), `WindProfile`
  (wind against height and time, from forecast-style speeds and directions or
  from a log's EKF wind; gives a `flightdata.WindModel`), `Sun` (pvlib position
  and Ineichen clear-sky irradiance at the aircraft's height, tabulated, times a
  cloud factor) and `MissionEnvironment` (gives a `flightdata.Environment` along
  a trajectory). Frame: x east, y north, z up, flightdata's frame for a
  north-facing `Origin`.
- **Solar** (`performance.solar`): `SolarArray`, cell groups with a body-axis
  normal, plane-of-array irradiance (isotropic sky, incidence modifier) times an
  efficiency at the three ends, so the power changes with heading and bank.
  `PerformanceModel.solar` holds it and saves it. MACE0's 50 cells come from its
  `SolarWing` at `SolarWing.cell_power` (2.5 W per cell at 1000 W/m^2,
  efficiency 0.148), with +-10% ends assumed.
- **Battery** (`mission.battery`): open-circuit voltage per cell against charge
  (typical LiPo and Li-ion curves, not measured on our packs) less I R, the
  current for a power and the pack's limit, charging with an efficiency and
  spilling when full, the reserve, and the resistance fitted from a log (MACE0:
  0.017 ohm for the two packs together). No cold effects: no data.
- **Missions** (`mission.waypoints`): `.waypoints` files and a log's uploaded
  mission into legs (takeoff, waypoints with hold time, loiter turns, time,
  unlimited and to altitude, speed changes, DO_JUMP, RTL, land); a scripted path
  is a `Pattern` (duration or laps, airspeed, bank, height band).
- **Simulator** (`mission.simulator`): point mass in time steps with line and
  loiter guidance, crab into the wind, bank from the turn rate within the bank
  limit, climbs cut back to what the propulsion can do, battery stepped on load
  less solar; settings from ArduPlane parameters. Two ArduPlane behaviours
  matter at altitude and are modelled: airspeed commands are equivalent
  airspeed (22% more true airspeed at 4000 m), and loiter radii are scaled by
  EAS2TAS^2 (NAVL1_LIM_BANK 0; SITL flew a 150 m loiter at 238 m at 4400 m).
  Output as a `flightdata.State` and `Environment`.
- **Feasibility** (`mission.feasibility`): the mission at low/likely/high, battery
  at landing against the reserve, point of no return (energy left less reserve
  against the energy to fly home into the wind and land), and per leg the climb
  achieved against commanded, smallest stall margin and ground speed, propulsion
  and battery in range.
- **Replay** (`mission.replay`): the model along a logged flight as flown, solar
  against the sun at the log's GPS time; and a log's mission flown again in the
  simulator, compared item by item.
- `PolynomialPropulsion` (power = idle + c1 T + c2 T^2), fitted with
  `propulsion_kind="polynomial"`, for SITL, whose battery draws 50 A x
  throttle^2 with thrust in proportion to throttle. The SITL model now matches
  its powered windows within 1-2% (the momentum fit read 4-6x high). The
  momentum fit stays the default for MACE0.

**MACE0 replayed** (`examples/solar_plane/mace0/mace0_replay.py`; printed only,
logs local): energy over the airborne part of each flight, measured against the
hybrid model's likely (low-high in brackets), with the logs' airspeed scales
applied:

| Log | Load measured (Wh) | Model | Measured / model | Solar measured / clear sky |
| --- | ---: | ---: | ---: | ---: |
| glides (fit) | 153 | 146 (131-161) | 1.05 | 1.11 |
| glides_crash (fit) | 74 | 69 (61-76) | 1.07 | 0.92 |
| thrust (fit) | 97 | 105 (90-119) | 0.92 | 1.17 |
| kenya_1 (check) | 123 | 121 (108-134) | 1.01 | 0.85 |
| All | 446 | 441 (389-491) | 1.01 | 0.97 |

- The load (propulsion and electronics, the battery monitors 0 and 1, which
  read the load: on the ground in sun the packs charge while they read +0.2 A)
  is predicted within 8% on every flight and within 1% on Kenya, which took no
  part in the fit. Every flight is inside the low-high band. The predicted
  model alone reads 1.47x low, as in phase 1.
- Net battery energy (load less solar) is 205 Wh measured against 191 Wh
  predicted over the four flights, 14 Wh (7%) more used than predicted; on
  Kenya the solar nearly covers the load (-1.5 Wh measured, -25 Wh predicted),
  so the error there is the solar's 22 Wh.
- Solar: the 2.5 W per cell assumption with clear sky gives 0.97 of the measured
  energy overall, 0.85-1.17 per flight. Clouds are not known for these flights,
  so this does not yet separate the cells' efficiency from the weather.
- mace_02_thrust's mission flown again in the simulator (its parameters, its EKF
  wind, the sun at its time, the hybrid model) over items 3-70 in AUTO: 12.2 min
  logged against 12.8 simulated, load 45.5 Wh logged against 43.1 simulated
  (1.06), solar 15.1 against 14.5 Wh. Its battery capacity is not known
  (BATT_CAPACITY 3300 mAh is less than Kenya drew from each pack); 2 x 5 Ah is
  assumed, which only sets the state of charge.

**SITL mission** (`examples/sitl/sitl_mission.py`, `sitl_mission.waypoints`,
`sitl_mission_comparison.csv`): climb, legs at 18 and 24 m/s with a 100 m climb,
three loiter turns, a 180 s loiter descending at 16 m/s and RTL at the 4000 m
site in a 5 m/s westerly, flown in ArduPlane SITL and predicted with the SITL
plane model fitted to the calibration flight. Over the items flown in AUTO
before RTL: 12.6 min and 9.6 Wh in SITL, 13.2 min and 9.5 Wh predicted (SITL /
predicted 1.01). From the second leg (the first starts where SITL's ground roll
and eastward climb-out ended): 10.7 min in both, 8.4 against 8.3 Wh (1.02).
Per item the energy agrees within 0-7% except the leg out of the timed loiter
(0.39 against 0.46 Wh: the simulator leaves the circle at a different point).

Not in phase 2: forecasts (phase 5), cold battery effects (no data), a measured
open-circuit curve and capacity for the MACE0 packs, the solar cells' own
efficiency against clouds, a takeoff ground roll, ArduPlane's TECS trading
airspeed for height, and the loiter radius from NAVL1_LIM_BANK when it is set.

Two things found on the way:

- `FlightLog`'s cache could not be read back: ardupilot_log_reader's `Ardupilot`
  recursed in `__getattr__` when unpickled. The cache now stores the parsed
  messages; the library is fixed on ArdupilotLogReader branch `fix-pickle`
  (pushed; the submodule here points at it; acdesign does not rely on it).
- PyFlightCoach's geometry and FlightData repositories on GitHub are frozen
  (rulesets block all branch creation and updates; "development continues
  privately"). They were unfrozen the same day (decision 11), and the ISA with
  an offset and the tabulated wind moved into them; `acdesign.mission.environment`
  uses them. The SITL and MACE0 results above do not change.

## Phase 3 results (2026-12-14)

Built on branch `mission-model`, with the MAVLink part in FlightData (branch
`mavlink`, pushed; the submodule here points at it):

- **MAVLink into a `Flight`** (FlightData, `flightdata.flight.mavlink`):
  `MavlinkRecord` keeps one vehicle's telemetry as it arrives and gives it as
  a `Flight` on the ATTITUDE times: position and EKF velocity, local position,
  GPS, VFR_HUD airspeed, static pressure, ArduPilot's wind, every battery
  monitor (BATTERY_STATUS ids as instances), raw IMU, RC in and out, flight
  mode, and any other field as an extra column. Messages without a time are
  put on the boot time from their arrival; UTC comes from SYSTEM_TIME; the EKF
  origin from GPS_GLOBAL_ORIGIN or worked back from LOCAL_POSITION_NED. The
  parameters and the mission are kept when they pass by (a ground station's
  download on connecting). `Flight.from_tlog` reads Mission Planner tlogs and
  `MavlinkListener` listens to UDP in a thread, never sending. Tested on a
  three-minute SITL tlog at Mission Planner's usual rates (attitude and
  VFR_HUD 4 Hz, the rest 2 Hz), committed there. FlightData's own suite has
  33 failures and 1 error that are there on its `main` too (state and rotation
  interpolation, table resampling); the 8 new tests pass.
- **`flight_state` from any `Flight`** (decision 2): a log's and
  telemetry's go through the same function. Without static pressure the
  density is the ISA's at the GPS altitude, without the monitors' energy count
  the energy is integrated, and throttle, IMU, wind, angle of attack and
  mission item are optional. The mission item is now a column of the log's
  `Flight` (from MISE), as MISSION_CURRENT gives it. The SITL mission
  comparison (`sitl_mission_comparison.csv`) does not change.
- **Replay through the live path** (`acdesign.live.sources`): a `.tlog`, or a
  `.bin` turned into the telemetry ArduPilot would have sent at Mission
  Planner's rates (`bin_telemetry`: attitude, position, VFR_HUD, pressure,
  wind, battery monitors, mode, mission item, GPS time, parameters and the
  mission), fed into the same `MavlinkRecord` at a chosen speed, optionally
  sent on over UDP. The SITL mission's `.bin` through this path against its
  own `flight_state`: true airspeed within 0.07 m/s rms, energy used within
  0.01 Wh, wind within 0.03 m/s.
- **State estimate** (`acdesign.live.monitor`): position and distance from
  home, height, EAS and true airspeed, ground speed and climb, ArduPilot's
  wind, load and solar power, energy used (the monitors' count, less the
  integrated solar), state of charge counted from the starting voltage and
  from the voltage corrected for the current, mode and mission item; and the
  airspeed calibration on the flight so far (decision 10) every 30 s, once
  there are 120 s of straight flight over four of eight heading sectors; the
  scale warning is dropped when the scale in use is this flight's own.
- **Forward prediction** (`acdesign.live.predict`): the simulator now starts
  in the air at a leg (`Simulator.run(start=...)`), at low, likely, high and
  "measured" (likely times the measured over modelled power of the flight,
  after five minutes, when it differs by 2% or more). The leg is found from
  the mission item and the pass over it (DO_JUMP); a line starts where the
  item began, a loiter has the turns or time flown taken off; RTL or no
  mission is the return home. It gives the battery at landing and its margin
  over the reserve, the time to landing, the point of no return, the next two
  legs' checks, and the best airspeeds at the likely end: endurance, and
  least energy per kilometre along this leg and towards home in the current
  wind (within the polar's CL range). The wind is ArduPilot's over the last
  ten minutes, against height; the sun is cut by the measured over clear-sky
  solar power of the last five minutes. A prediction stops at a two-hour
  horizon.
- **Model against measurement** (decision 1): the model along the flight as
  flown (`mission.replay`), measured over likely load over the last minute,
  five minutes and the flight, against the model's band; the alarm is the
  five-minute ratio outside the band (at least 1 -+ 5%) for 60 s. Solar
  measured over clear sky is shown, not alarmed (clouds).
- **Dashboard** (`acdesign-live`, `acdesign.live.app`; the `live` extra adds
  Dash): tiles for the state, the prediction table, best airspeeds, the model
  check and the airspeed calibration, and charts of the track with the
  mission and the predicted path, battery power against the model band, the
  residual, height and state of charge flown and predicted. (Simplified on
  2026-12-15: see the end of this section.) All scripts are
  served by the page itself (no internet); pure Python, so Windows as Linux;
  only listens. `--replay FILE --speed N` replays a log; `--record` keeps a
  tlog of what arrived; `--no-dash` prints instead. An aircraft is a small
  JSON file (model, battery, battery monitors, airspeed scale, waypoints):
  `examples/sitl/sitl_aircraft.json`.
- **Speed**: the wind lookup goes to the table directly (51 to 2 us), the sun
  too, and `PerformanceModel.operate` broadcasts only what it must (109 to 34
  us with scalars; the same values): a simulator step went from 490 to about
  260 us. A prediction (four ends) of the rest of the 16-minute SITL mission
  takes 0.05-0.3 s; of a long solar loiter capped at two hours, about 4 s, in
  its own thread (estimates stay at 1 s).

**Against SITL through Mission Planner's MAVLink mirror**: ArduPlane SITL
(`examples/sitl/sitl_live.py fly --via mp`) sent its telemetry to Mission
Planner 1.3.81 (under mono, on a virtual display) on UDP 14551, Mission
Planner's mirror (UDP client) sent it on to 127.0.0.1:14555, and
`acdesign-live --listen udpin:0.0.0.0:14555` ran the dashboard on it.
The whole SITL mission (16.7 min, 40 800 messages) went through; the
dashboard showed SITL's wind (5.0 m/s from 270), the airspeed scale (1.000,
rms 0.22 m/s, once it had turned enough) and measured over modelled power of
0.94-1.03, with no alarm. Its predictions against what SITL then did (the
recorded stream, replayed): the energy to get home predicted at 143, 383 and
622 s was 10.47, 6.65 and 1.78 Wh against 10.18, 6.64 and 1.94 Wh flown
(0.97-1.09), the time 0.5-0.9 min long; over the next 5 minutes 0.94-1.07,
over the next 10 minutes 0.96-1.07, except a window ending in SITL's loiter
at home after RTL (1.47). A prediction took 0.04-0.3 s. The parameters and
the mission did not come through: Mission Planner downloaded them before the
mirror was started, so the mission came from the .waypoints file and the
simulator's settings from its defaults. SITL's own UDP output was recorded
as a ground station would (the FlightData test tlog, with the parameter and
mission downloads) and replayed through the tool; the listener itself is
tested over UDP in FlightData.

**On replayed logs** (`acdesign.live.check.replay_check`: each prediction's
likely battery energy over the next 5 and 10 minutes against what the log
then drew):

- SITL mission (`.bin` replayed as telemetry): from 90 to 510 s, the
  predicted energy to get home was 9.56, 7.29 and 1.88 Wh against 9.67, 7.56
  and 2.11 Wh flown (-1% to -11%), the time 0.6-0.9 min long; over the next
  10 minutes 0.99-1.07 of the prediction, except where the window runs into
  SITL's loiter at home after RTL (the simulator lands) or ends in it (1.22).
- MACE0 `mace_02_thrust` (the hybrid model, printed only): over the first AUTO
  pass the next five minutes used 0.94-1.25 of the prediction (10 minutes:
  1.03-1.26). In the second pass, at the same airspeeds, the log drew about
  40% less load than in the first (2.9 against 5.1 Wh in the two minutes at
  12 m/s) and used 0.23-0.85 of the prediction: the flight, not the tool (the
  model residual fell to 0.93 over that pass).
- MACE0 `kenya_1` (check log, its long AUTO loiter): the battery is near
  break-even (solar about equal to the load), so energies, not ratios. The
  load holds (measured over likely 0.97-1.00 through the loiter). The solar
  does not, at first: in the loiter's first ten minutes the predictions said
  -0.5 to +0.7 Wh over the next ten minutes where the battery gained 7-10 Wh,
  with the five-minute solar ratio (the prediction's cloud factor) at
  0.80-0.93; after that, with the ratio at 1.06-1.20 (the cap), -8.9 against
  -8.9 and -8.4 Wh. Each prediction took about 4 s (two hours ahead, four
  ends). Taking the last five minutes' solar ratio as the cloud for the
  next two hours is the weak part for a solar aircraft (phase 5, with
  forecasts).

Found on the way:

- Mission Planner keeps UDP 14550 open for its auto-connect even when
  connected another way, so on the same laptop the mirror has to go to
  another port (14555 here). Its mirror forwards only while it has a link
  (a reconnect is needed after the vehicle reboots), and closing the mirror
  window stops it. It also answers terrain requests, so SITL flew into the
  altiplano's hills on the first run; the harness now keeps the ground flat.
- ArduPilot 4.7 calls the stream rates `MAVn_*` (SERIAL0 is `MAV1`, so the
  old `SR1_*` is `MAV2_*`), and reads them at boot.
- A vehicle's first heartbeat on a link can come after a thousand other
  messages; the record takes the vehicle from its autopilot component too.
- The prediction's cloud factor first went into the shared environment, so
  the next residual's "clear-sky" solar model had it, and on Kenya it swung
  between predictions; the prediction now has its own copy.

**The dashboard simplified** (2026-12-15, at the user's request: Mission
Planner is the ground station in the field, so the page leaves out what it
shows, and fits one screen without scrolling). `docs/live.md` says how to run
it. The page now has:

- drag and propulsion against the model in 10 s bins against time
  (`live.bins`): a glide bin (motor off throughout) measures CD from the
  energy rate; a powered bin's CD is the propulsion model's thrust for the
  measured power, less the energy rate; the propulsion efficiency is the
  thrust power the polar's drag needs over the battery power. Each against
  the model's ends at the bin's own CL, Reynolds number and thrust, with a
  2-minute rolling median drawn through the bins. While powered the two are
  one measurement (battery power) seen two ways; only glides separate them.
  Scaling the propulsion check's drag by the glides was tried and dropped:
  on Kenya the 14 glide bins gave 0.76 x the polar with an interquartile
  range of 0.1-1.7 (short, gusty glides), and a freewheeling prop's glide
  would not apply to powered flight anyway. On Kenya the powered bins scatter
  0.7-1.6 x the model (interquartile) at 10 s, 1.0-1.3 at 60 s, so the median
  is what to watch;
- the best airspeed to the next waypoint (the existing least energy per
  kilometre along the leg), with the distance and time to it, or the
  endurance speed on a loiter;
- the battery (state of charge, with the mAh drawn from the integrated net
  current; predicted mAh from the predicted state of charge and the
  capacity) and the height with the waypoints, flown and predicted, and the
  battery at the end (likely, low-high, mAh in all, margin over the reserve,
  point of no return).

The map, the state tiles, the prediction table, the airspeed calibration card
and the power and residual charts are gone; the alarms stay in the header.
Checked on the SITL live log and on Kenya replayed at 10x in the browser at
1366 x 768.

**No measured wind** (2026-12-22): ArduPilot sends WIND as exactly zero until it
has an estimate, and the tool took that, or no WIND at all, as calm air without
saying so; with a forecast loaded the zero was blended into the forecast. Now
both count as no wind: the best airspeeds use the wind the simulator is run in
(ArduPilot's of the last ten minutes, else the forecast's, else calm), and an
alarm and a line on both cards say which. Unchanged when the wind is there.

Not in phase 3: reading the mission from the vehicle (the tool sends
nothing: the mission comes from the .waypoints file, or from the telemetry
when the ground station downloads it while the tool listens), forecasts in
the prediction (phase 5), a takeoff ground roll and ArduPlane's TECS in the
simulator, and recalibrating the model itself on the fly (the "measured" end
scales the power instead).

## Phase 4, so far (2026-12-22)

MACE2's design is fixed and the aircraft nearly built, between two of the design
options; the user will confirm its dimensions. The tools are ready with placeholder
dimensions: see [tasks/mace2-flight-test-tooling.md](../tasks/mace2-flight-test-tooling.md)
and [flight_test.md](../flight_test.md). The model is still to be fitted to flights.

## Phase 5 results (2026-12-14)

Built on branch `mission-model`, in `acdesign.mission` (`forecast`,
`monte_carlo`, `optimise`) and the live tool; no new dependencies (HTTP with
the standard library's urllib). Weather data by Open-Meteo.com (CC BY 4.0).

- **Forecasts** (`mission.forecast`): Open-Meteo, no key. Wind, temperature
  and geopotential height on the pressure levels from the ground to about
  3.6 km above it (600-400 hPa, 4.4-7.6 km, at the stand-in site), wind at
  10 m, cloud cover and the global irradiance, hourly. Three kinds, held alike
  with a member axis: the deterministic forecast (16 days), the ECMWF IFS
  ensemble (51 members, 15 days) and "analogue" days (the same date +-14 days
  in past years, from the historical forecast archive: the season's spread,
  for planning further ahead than a forecast reaches). Into the
  `MissionEnvironment`: a `WindProfile` against height and time; the ISA
  temperature offset and sea-level pressure fitted to the levels (density
  within 1-2% rms of the levels'; the altiplano in February is 18-21 K warmer
  than the ISA); and the cloud factor against time, the forecast's irradiance
  over pvlib's clear sky. The weather model's own clear sky is 12-17% below
  pvlib's Ineichen at the stand-in site in clear hours (forecast 0.87,
  ensemble 0.89, archive 0.83-0.84), so the factor is divided by that ratio,
  measured in each download (its brightest hours where there are no clear
  ones: 0.90 at the Kenya site). Each download is cached to a JSON file
  (ACDESIGN_CACHE/forecasts, or a folder of your choice) with the hours it
  holds; a cached one is used when it is new enough (3 h; an archive one at
  any age), offline, or when the download fails, and its age is logged
  whenever it is used ("fetched 2026-12-14 11:30 UTC, 3.2 h old").
- **Live prediction with the forecast** (`LiveMonitor(forecast=...)`,
  `acdesign-live --forecast FILE|auto`): the forecast's wind, air and cloud
  ahead, with ArduPilot's wind and the measured solar fraction now; the
  difference fades over `wind_tau` (1 h) and `cloud_tau` (30 min) ahead
  (`blend_wind`, `blend_cloud`). "auto" fetches (or takes from the cache) the
  forecast for the home site and the flight's time, the archive for a
  replayed old log. The dashboard shows the forecast and its age.
- **Monte Carlo** (`mission.monte_carlo`): each part of the model (polar,
  propulsion, solar efficiency) drawn on its own between its low, likely and
  high ends (triangular, mode at likely), and the forecast's member drawn,
  one simulator run per draw in worker processes. It gives the probability
  of landing above the reserve, of never going below it in flight (a solar
  aircraft can dip below and recharge), of each leg being feasible, the
  margin's percentiles, the draws that did worst and the rank correlation of
  the lowest margin with each part and each member's weather.
  `MonteCarloPool` keeps the workers with the model and environments for
  many plans (an optimiser's), and takes fixed draws.
- **Optimisation** (`mission.optimise`): a bounded compass search over a plan
  dataclass with cached evaluations; the objective is the caller's.
- **Simulator**: a plain-Python path for one point in the environment and
  solar lookups (same results to 1e-13; a 2.7 h mission at 2 s steps from 2.2
  to 0.9 s); a launch time on the environment's time base (`t0`, also in
  `feasibility`); a `Pattern` flies at its own airspeed and a fixed radius
  (not scaled with altitude as ArduPlane's loiters are), and the airspeed
  goes back to the one before it afterwards. 2 s steps agree with 1 s within
  0.3% of the energy; 4 s steps drift by 2%.
- **Scripted paths**: NAV_SCRIPT_TIME items are read as Patterns through a
  describer per script command (`circles_script`; an aircraft file names it
  as `"scripts": {"1": "circles"}`), and a live prediction that starts on a
  Pattern takes off the time flown. Environments pickle (the flightdata wind
  model is rebuilt), for worker processes on Windows too.

**A February plan at the stand-in site** (`examples/february/february_plan.py`).
The aircraft is MACE0, the only one with a model (MACE2 waits on phase 4):
the hybrid model (decision 10), with two 4S 5 Ah packs as assumed in phase 2
and a 20% reserve (29 Wh above the empty end). A forecast does not reach
February yet, so the weather is the analogue days: 10 February +-14 days in
2024-2026, 87 members, from the archive; in the median the air is 19.7 K
warmer than the ISA, the wind 2-3 m/s at 4.4-6.6 km, and the late morning's
cloud factor 0.97 (5% of days below 0.6, the afternoon's convection). The
mission: take off, climb in circles over home to 6000 m, fly 5 km east, two
hours of a scripted pattern (circles) at 6000 m, home at that height, down in
circles, land: 2 h 40 min. The script's patterns go into the .waypoints as
timed loiters, with a note of what the script flies.

| | Base plan | Optimised in the median weather | Optimised over the weather's spread |
| --- | --- | --- | --- |
| Launch, local | 10:00 | 13:08 | 12:00 |
| EAS climb / transit / pattern (m/s) | 12 / 13 / 12 | 11.5 / 11.5 / 12 | 11.8 / 11.5 / 11.5 |
| Pattern radius | 150 m | 150 m | 400 m (the search's bound) |
| Median weather, high end: lowest margin in flight | 25 Wh | 76 Wh | 73 Wh |
| Median weather, low / likely / high: margin at landing | 124 / 124 / 52 Wh | 124 / 124 / 115 Wh | 124 / 124 / 124 Wh |
| Monte Carlo, 200 draws: lands above the reserve | 98% | 96% | 98% |
| never below the reserve in flight | 96% | 96% | 97% |
| every leg feasible | 95% | 97% | 95% |
| battery empty | 2 | 6 | 3 |
| lowest margin in flight: 5th / 10th / 50th percentile | 6 / 34 / 61 Wh | 16 / 53 / 88 Wh | 65 / 75 / 85 Wh |

(124 Wh is a full battery's margin. Point of no return: the base plan's at
the high end is 36 min after the launch, in the climb, where the battery is
lowest; the optimised plans have none. This was first given as 276 min, "after
landing": the report counted from the environment's start at 06:00, not from the
10:00 launch. Corrected 2026-12-22. The energy to get home counts no solar
power, so with the sun on the cells it is on the safe side.)

- In the median weather MACE0 is solar-positive at 6000 m in February: the
  load is 370 Wh and the sun gives 380 Wh over the base plan at the likely
  end, so the battery's lowest point is the climb, and the plan's question is
  when to launch.
- Optimising the plan in the median weather moves the launch to 13:08, where
  the median sun is best, and the Monte Carlo shows the cost: the afternoon's
  cloudy days (members with a cloud factor of 0.35-0.4) empty the battery in
  6 of 200 draws against 2. Optimised over the spread instead (the 10th
  percentile, over every third member, of the lowest margin with the model at
  its high end), it launches at 12:00, slows to 11.5-11.8 m/s and flies wider
  circles (less bank): the 5th percentile of the lowest margin goes from 6 to
  65 Wh, landing above the reserve stays at 98%, and the failures are two
  overcast days (cloud factor about 0.5) on which no launch time of this
  mission works.
- Climbing to store solar energy as height did not pay in this mission: the
  top stayed at 6000 m, since the battery is full by the end on most days
  anyway.
- What the lowest margin hangs on (rank correlation): the day's cloud (+0.7),
  the propulsion's end (-0.5), the 10 m wind (+0.6: windy days are the clear
  ones), the solar efficiency's end (-0.4). 3-5% of draws have a leg with a
  ground speed under 3 m/s: windy days at 11.5 m/s EAS.
- Times: a run is 0.9 s, the Monte Carlo 35-40 s on 15 workers, the
  optimisation 6 min (64 plans, 29 runs each).
- The predicted model (the committed outputs: `examples/february/*_predicted*`)
  lands above the reserve in every draw, as it reads about 1.5x low in power;
  the hybrid's outputs stay in the excluded flight_test_data.

**SITL cross-check of a scripted path** (`examples/sitl/sitl_pattern.py`,
`scripts/pattern_circles.lua`, `sitl_pattern_comparison.csv`): a Lua script
flies NAV_SCRIPT_TIME items as circles of a fixed radius about the waypoint
before them, at an airspeed and height given in the item, for a time it ends
itself (the item's own timeout is 8 bits, at most 255 s: a first run's 480 s
items ended at 224 s). It commands body rates and throttle: the bank for the
ground track's turn, pitch for the climb the height error asks, and a PI loop
on the airspeed. The mission at the 4000 m site in a 5 m/s westerly has two
8-minute script items (150 m at 16 m/s, 400 m up; 250 m anticlockwise at
22 m/s, 500 m up), flown in ArduPlane SITL and by the simulator as the
Patterns that describe them, with the SITL plane's model:

| | SITL | Simulator |
| --- | ---: | ---: |
| Circle 1: radius (10-90%) | 151.4 m (150.9-151.7) | 150.4 m (143-159) |
| Circle 2: radius (10-90%) | 251.8 m (251.5-252.1) | 251.8 m (245-260) |
| Heights, airspeeds | 400.1 / 500.1 m, 16.0 / 22.0 m/s | as set |
| Median bank | 15.9 / 18.8 deg | 13.3 / 16.0 deg |
| Script items: time, energy | 16.0 min, 10.81 Wh | 16.3 min, 11.28 Wh |
| All items in AUTO: time, energy | 21.1 min, 13.68 Wh | 21.9 min, 14.40 Wh |

SITL over predicted energy is 0.96 on the script items (0.97 and 0.96 each)
and 0.95 over the mission. The script holds its circle in the wind by banking
for the ground speed; the simulator banks for the airspeed, so its bank is
2-3 degrees less on average. The SITL mission of phase 2 does not move
(1.010 and 1.020).

**The forecast on MACE0's Kenya flight** (`mace0_live_check.py`, printed
only): kenya_1 replayed through the live path every 60 s, the likely battery
energy over the next 10 minutes against what the log drew, with Open-Meteo's
archived forecast for the place and day. Over the AUTO loiter (20
predictions):

| Prediction's sun | rms error | Early loiter, mean error | Late loiter, mean error |
| --- | ---: | ---: | ---: |
| Measured ratio of the last 5 min, held (phase 3) | 6.5 Wh | -7.4 Wh | -0.7 Wh |
| Forecast, the measurement now fading over 30 min (the default) | 6.9 Wh | -7.8 Wh | -1.7 Wh |
| Forecast alone | 6.8 Wh | -6.1 Wh | -7.5 Wh |
| Measured ratio kept, shaped by the forecast | 7.1 Wh | -8.1 Wh | -1.3 Wh |

The forecast does not do better on this flight. Its cloud factor is about 1.0
through the loiter (once normalised; no change forecast), while the measured
solar over the clear-sky model went from 0.80 to 1.20 (the cap) as the sun
rose. Early in the loiter every version says the battery holds level where it
gained 7-10 Wh; late, the held measurement (at the cap) is right and the
forecast alone is not, because the cells gave 20% more than the model's
clear-sky power, which no cloud forecast can supply. So the weak part is the
level of the solar model on this flight, not the cloud ahead: a 30-minute
loiter cannot show the hours-ahead cloud a forecast is for. Before the
forecast's clear sky was normalised (no clear hours at the Kenya site), the
forecast alone was worse (8.8 Wh rms).

Not in phase 5:

- MACE2: the plan flies MACE0 until MACE2 has a model (phase 4); the script
  reruns with another model and battery.
- The exact Chile site (decision 5): `SITE` in the February script and the
  forecast cache are per site.
- The live tool takes the forecast's median member only; the ensemble's
  spread goes into the Monte Carlo before the flight, not into the live
  prediction.
- The cloud factor is the ground's: an aircraft above low cloud gets more sun
  than it says. The temperature offset is one number per window (fitted over
  the levels), not against time.
- On Kenya the solar model's level, not the cloud, is what the live
  prediction misses; the measured solar over the clear-sky model is capped at
  1.2 and was at the cap late in the loiter.
- Paths other than circles in the Lua script (figures, lines); the simulator's
  Loiter banks for the airspeed where the script banks for the ground speed
  (2-3 degrees less bank at 5 m/s of wind).
- Forecast-driven replanning in flight (the optimiser runs before the flight).

## Review before merging (2026-12-22)

The branch was reviewed against `main` for a pull request. Fixed, each with a test
unless noted:

- **Point of no return** in the feasibility report counted from the environment's
  start, not from the launch (the February base plan above).
- **Replay's sun** was early by the time on the ground before takeoff:
  `replay_environment` starts at the log's first sample, `replay` counted from the
  first airborne one. The MACE0 solar figures in the phase 2 table and in the
  notebook's section 3 move a little; the load figures do not. They need the
  local logs: run `mace0_replay.py` again.
- **Live tool started in flight**: the energy used before the tool started was
  taken off the battery twice, and with the motor running from the start the
  battery was taken as full. The voltage, corrected for the current, now gives the
  starting charge, with a warning.
- **Live tool after an autopilot reboot** kept the old time base (so the sun was at the
  wrong time) and the old starting charge. It now starts again.
- A prediction that finished during an update was lost until the next one.
- **Forecasts**: a busy or failing server (429, 5xx) now falls back to the cached
  forecast; one fetched the day before covers the flight offline; windows
  ending after 23:00 UTC are covered.
- A waypoint at latitude and longitude 0 (where the aircraft is) and a DO_JUMP to
  a missing item crashed the mission reader.
- A mission running past the tabulated sun now says so; an error for a missing
  battery monitor names the log (no test for this one).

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

11. **PyFlightCoach changes** (answered 2026-12-14): the public Python
    libraries stay current. The aerobatics work has moved to private Rust
    versions, but development of the Python geometry, FlightData and
    ArdupilotLogReader continues in public, so general flight-data changes
    (ISA with an offset, a tabulated wind model, `.tlog` and live MAVLink into
    a `Flight`) go there as planned. The "frozen" rulesets on geometry and
    FlightData were deleted and their descriptions changed to "in public
    development" (2026-12-14, with the user's go-ahead). The ISA with an offset
    is now geometry's `Air.isa` (branch `isa-air`) and the wind table
    FlightData's `WindModel.table` (branch `wind-table`); both are pushed and
    the submodules here point at them. Merged to their `main`s (2026-12-14):
    ardupilot-log-reader 0.4.2 (the pickle fix) is on PyPI and its floor
    raised; pfc-geometry 0.2.25 and flightdata 0.3.11 are merged with their
    versions bumped but not published yet: Actions is now enabled on both and
    their publish workflows build, but they have no PYPI_TOKEN secret, so the
    publish step fails. Once the token is added, run "Publish to PyPI" by hand
    (workflow_dispatch) in each. The PyPI versions stay behind until then
    (accepted); the floors are raised once they are published, before this
    branch merges to `main`.
    2026-12-22: pfc-geometry 0.2.25 is on PyPI and the MAVLink reader is merged
    to FlightData's `main`; the floors here are raised to 0.2.25 and 0.3.11.

12. **Phase 5 accepted** (2026-12-14): the results and the choices behind
    them, as walked through with the user. Among them: the analogue days for
    February until a forecast reaches it; the cloud factor divided by the
    weather model's own clear-sky ratio; the forecast optional in the live
    tool (the default stays the held measurement, which did better on Kenya);
    the parts drawn independently in the Monte Carlo; "the reserve at the low
    end" read as the model's high battery-power end; the optimiser's score the
    10th percentile over the weather of the lowest margin in flight; and the
    February mission, battery and bounds as placeholders until MACE2 and the
    exact site.

## Related items

- tasks/propulsion-hardware.md: the real MACE0 props and motors set the
  propulsion map from prediction; fitting from logs covers it meanwhile.
- tasks/mace2-mass-budget.md: the MACE2 mass for its predicted model.

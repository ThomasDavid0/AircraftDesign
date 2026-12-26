# Flight testing an aircraft

How to go from an aircraft's dimensions to a performance model checked in flight,
with MACE2 as the example. [live.md](live.md) has the laptop set-up and the live page.
All commands run from the repository root, and are the same in PowerShell on Windows and
in a Linux shell, except `<LAT,LON,ALT>` and the dates and times, which are yours to fill in.

**Where things go.** The repository is public, so the real dimensions, weights, sites, logs and
fitted models stay out of it: they live in `local/mace2/`, which git ignores. Only placeholders
are committed. Back that folder up yourself, and copy it to the field laptop (a USB stick or a
private drive), as `git pull` will not bring it.

## 0. Set up and rehearse

Set up the laptop as in [live.md](live.md#setting-up), then try everything at the desk on
made-up flights. This makes the working folder, a mission, and two invented flights:

```sh
uv run python examples/solar_plane/mace2/mace2_as_built.py --init
uv run python examples/solar_plane/mace2/mace2_as_built.py
uv run acdesign-cards local/mace2/mace2_aircraft.json "--home=52.0,-1.0,100" --waypoints local/rehearsal/calibration.waypoints --out local/rehearsal/card.md
uv run acdesign-rehearse local/mace2/mace2_aircraft.json local/rehearsal/calibration.waypoints --out local/rehearsal
uv run acdesign-live --aircraft local/mace2/mace2_aircraft.json --waypoints local/rehearsal/calibration.waypoints --replay local/rehearsal/rehearsal_powered.tlog --speed 10
uv run acdesign-fit local/mace2/mace2_aircraft.json local/rehearsal/rehearsal_powered.tlog local/rehearsal/rehearsal_glides.tlog --out local/rehearsal/fit
```

The live page is at <http://127.0.0.1:8050>; Ctrl-C stops it. `acdesign-rehearse` prints how its
invented aircraft differs from the model, and the fit's report should find about that: 1.15 times
the drag, an overall efficiency of 0.5 and an airspeed scale of 1.05.

`examples/sitl/sitl_test_day.py` does the same with ArduPilot's own simulator (Linux only), sending live
telemetry with dropouts, restarts or wrong battery monitors if asked; its docstring says how.

## 1. The aircraft's dimensions

Put the measured values in `local/mace2/mace2_as_built.toml` (made by `--init` above), add each
section to `confirmed` as it is checked, then make the model again:

```sh
uv run python examples/solar_plane/mace2/mace2_as_built.py
```

Weigh the aircraft ready to fly: drag and stall speed both follow the mass.

## 2. The test card and calibration mission

```sh
uv run acdesign-cards local/mace2/mace2_aircraft.json "--home=<LAT,LON,ALT>" --course 240 --waypoints local/mace2/calibration.waypoints --out local/mace2/card.md
```

`--home` is the field (latitude, longitude, metres above sea level), `--course` the
direction of the legs: into the wind. `--leg`, `--height` and `--laps` fit it to the airspace.
Keep the quotes and the `=`: PowerShell splits the numbers without them, and a southern
latitude would read as an option.
Look at the mission in Mission Planner against the field's boundaries.

## 3. The day before, with internet

```sh
uv run acdesign-check local/mace2/mace2_aircraft.json --waypoints local/mace2/calibration.waypoints --params local/mace2/mace2.param --launch "2027-01-05 11:00" --timezone Europe/London --fetch
```

`mace2.param` is the parameter list saved from Mission Planner. This says whether the
laptop is ready, what is still a placeholder, and whether the model can fly the
mission in the forecast wind. `--fetch` sends the field's position to Open-Meteo and leaves the forecast on the laptop: run it again
without `--fetch` at the field.

Check on the autopilot:

- `LOG_BITMASK` includes the battery, airspeed, attitude and throttle (CTUN) messages, and the SD card has room;
- the battery monitor that reads the motor and electronics is in `propulsion_batteries`, and the solar input's in `solar_batteries`. If one named there has no data, `acdesign-fit` stops with an error that names it, and the live page shows an alarm; if the two are the wrong way round, both say so after a minute of powered flight;
- the current sensors are calibrated against a meter: every power figure depends on them;
- `AIRSPEED_MIN` and `AIRSPEED_MAX` hold every airspeed on the card: ArduPlane ignores a commanded airspeed outside them;
- the airspeed sensor reads near zero with the cover on, and its tube is leak-free;
- the ESC brake is set, so that the prop folds in the glides. A freewheeling prop added about 0.006 to MACE0's CD.

## 4. The flights

Run the live tool from before takeoff ([live.md](live.md#connecting-to-the-telemetry) has the
Mission Planner side):

```sh
uv run acdesign-live --aircraft local/mace2/mace2_aircraft.json --waypoints local/mace2/calibration.waypoints --listen udpin:0.0.0.0:14555 --record local/mace2/logs/flight2.tlog
```
 Test flights go best in calm
air early or late in the day: rising air is the largest scatter in the results.

| Flight | What to fly | What it gives |
| --- | --- | --- |
| 1. Shakedown | Trim, control checks, and the approach to the stall at a safe height. Land with half the battery left. | The stall speed against the card's; the battery monitors and airspeed read sensibly |
| 2. Powered legs | The calibration mission: level legs in opposite directions at four airspeeds, then circles | The airspeed scale and the power against airspeed |
| 3. Glides | From the top of the band to the bottom at each card airspeed, motor off, wings level, holding the airspeed for 15 s or more; into and down the wind equally | The drag, on its own |
| 4. Climb | A minute or more at full throttle | The most the motor gives, which limits the mission's climbs |
| 5. Endurance | An hour or more loitering in the sun | The solar power against the clear-sky model, and the battery's capacity |

Aim for 30 steady windows each of glide and powered flight (each is 8 s, wings
level, constant airspeed). Until flight 2 has been fitted, plan the energy on twice the card's likely
power: MACE0 needed about 1.5 times its prediction.

## 5. After each flight

```sh
uv run acdesign-fit local/mace2/mace2_aircraft.json local/mace2/logs/flight2.bin local/mace2/logs/flight3.bin --check local/mace2/logs/flight4.bin
```

It takes `.bin` logs, or the `.tlog` from the laptop for a first look: telemetry dropouts are left
out, and a `.tlog` that ran through a battery change is split into its flights. It writes a new folder in
`local/mace2/flight_test_data/`: `report.md`, `charts.html`, the fitted models and an
`aircraft.json` for the live tool. The powered legs alone are not enough: the fit needs the glides to tell the drag from the
propulsion.

- `--check` logs take no part in the fit, so they test it. Keep one back.
- `--freewheeling LOG` leaves out the glides of a flight whose prop did not fold.
- `--temperature` is the air temperature at the field in degrees C. Give it: without it the density is the standard
  atmosphere's, and 10 degrees out moves the airspeed scale by about 1.8%, and the drag with it.
- `--mass` if it changed; `--airspeed-scale` to set the scale instead of estimating it from the wind.

Read "To look at" in the report first. Then:

- **Load ratio** near 1 on the check flight: the fitted model is good to use.
- **Airspeed scale** more than 3% from 1: correct `ARSPD_RATIO` before the next flight (multiply it by the
  scale squared), or set `airspeed_scale` in the aircraft file, not both. The new `aircraft.json` keeps the old scale, and
  the report gives both numbers. Drag goes with the cube of it.
- **Glides over the predicted model** say whether the drag is right; **powered over predicted**
  has the propulsion in it too.

The new `aircraft.json` uses the hybrid model (predicted drag, fitted propulsion). Once there are
enough folded-prop glides at several airspeeds, `--use flight` takes the fitted drag as well.

## 6. Deployment

Use the fitted aircraft file from here on, for the check, the live page and the plan:

```sh
uv run python examples/february/february_plan.py --aircraft local/mace2/flight_test_data/fit_DATE_TIME/aircraft.json "--site=<LAT,LON,ALT>" --timezone America/Santiago
```

Without `--site` it plans for the stand-in site. The station keeps its place and its height
relative to home (2000 m above); change `STATION` in the script once the real one is known. The
plan goes next to the aircraft file, so it stays out of the repository too.

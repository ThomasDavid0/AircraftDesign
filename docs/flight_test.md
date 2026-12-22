# Flight testing an aircraft

How to go from an aircraft's dimensions to a performance model checked in flight,
with MACE2 as the example. [live.md](live.md) has the laptop set-up and the live page.
All commands run from the repository root, and after the set-up only the forecast
needs the internet.

```sh
AC=examples/solar_plane/mace2/mace2_aircraft.json     # on Windows PowerShell: $AC = "examples/..."
```

## 1. The aircraft's dimensions

Put the measured values in `examples/solar_plane/mace2/mace2_as_built.toml`, add each
section to `confirmed` as it is checked, then make the model (needs AVL, so do this
before going to the field):

```sh
uv run python examples/solar_plane/mace2/mace2_as_built.py
```

Weigh the aircraft ready to fly: drag and stall speed both follow the mass.
Commit the result, so the field laptop gets it with `git pull`.

## 2. The test card and calibration mission

```sh
uv run acdesign-cards $AC --home 52.0,-1.0,100 --course 240 --waypoints calibration.waypoints --out card.md
```

`--home` is the field (latitude, longitude, metres above sea level), `--course` the
direction of the legs: into the wind. `--leg`, `--height` and `--laps` fit it to the airspace.
Look at the mission in Mission Planner against the field's boundaries.

## 3. The day before, with internet

```sh
uv run acdesign-check $AC --waypoints calibration.waypoints --params mace2.param --launch "2027-01-05 11:00" --timezone Europe/London --fetch
```

`mace2.param` is the parameter list saved from Mission Planner. This says whether the
laptop is ready, what is still a placeholder, and whether the model can fly the
mission in the forecast wind. `--fetch` leaves the forecast on the laptop: run it again
without `--fetch` at the field.

Check on the autopilot:

- `LOG_BITMASK` includes the battery, airspeed, attitude and throttle (CTUN) messages, and the SD card has room;
- the battery monitor that reads the motor and electronics is in `propulsion_batteries`, and the solar input's in `solar_batteries`. The live page and `acdesign-fit` stop with an error if one named there is not in the telemetry;
- the current sensors are calibrated against a meter: every power figure depends on them;
- the airspeed sensor reads near zero with the cover on, and its tube is leak-free;
- the ESC brake is set, so that the prop folds in the glides. A freewheeling prop added about 0.006 to MACE0's CD.

## 4. The flights

Run the live tool from before takeoff, with `--record` (live.md). Test flights go best in calm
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
uv run acdesign-fit $AC flight2.bin flight3.bin --check flight4.bin
```

It takes `.bin` logs, or the `.tlog` from the laptop for a first look. It writes a new folder in
`flight_test_data/` next to the aircraft file: `report.md`, `charts.html`, the fitted models and an
`aircraft.json` for the live tool. The repository ignores that folder: it is public, and the logs
and what is fitted to them are work data.

- `--check` logs take no part in the fit, so they test it. Keep one back.
- `--freewheeling LOG` leaves out the glides of a flight whose prop did not fold.
- `--mass` if it changed; `--airspeed-scale` to set the scale instead of estimating it from the wind.

Read "To look at" in the report first. Then:

- **Load ratio** near 1 on the check flight: the fitted model is good to use.
- **Airspeed scale** more than 3% from 1: correct `ARSPD_RATIO` before the next flight. Drag goes
  with the cube of it.
- **Glides over the predicted model** say whether the drag is right; **powered over predicted**
  has the propulsion in it too.

The new `aircraft.json` uses the hybrid model (predicted drag, fitted propulsion). Once there are
enough folded-prop glides at several airspeeds, `--use flight` takes the fitted drag as well.

## 6. Deployment

Use the fitted aircraft file from here on, for the check, the live page and the plan:

```sh
uv run python examples/february/february_plan.py --aircraft examples/solar_plane/mace2/flight_test_data/fit_DATE_TIME/aircraft.json
```

The site in that script is still a stand-in: change `SITE` and `STATION` once they are known.
Outputs of a model fitted to logs go next to the aircraft file, not into the repository.

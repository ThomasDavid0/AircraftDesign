# Running the live tool

`acdesign-live` reads the aircraft's MAVLink telemetry, compares the aircraft
with its performance model and predicts the rest of the mission, on one page in
a browser. It only listens: it never sends anything to the aircraft. Mission
Planner stays the ground station; the page shows only what Mission Planner does
not:

- **Drag coefficient** and **propulsion efficiency** against the model, in 10 s
  bins against time, with a 2-minute rolling median as the line to watch. A step
  in the median that holds says something on the aircraft has changed.
- **Best airspeed** to the next waypoint in the current wind (least energy per
  kilometre over the ground), or the endurance speed on a loiter, with the
  stall speed.
- **Battery and height** against time: the state of charge with the charge drawn
  (mAh), and the height with the waypoints, flown and then predicted to the end
  of the mission (or the two-hour horizon). Beside it is the battery at the end:
  at the model's likely power, or, after five minutes of flight, at the power
  measured so far if that differs from it by 2% or more; the model's low-high range, mAh in all, margin over the reserve and the point
  of no return.

Alarms appear along the top: no telemetry for 10 s, measured power outside the
model's band for a minute, the airspeed calibration, a battery voltage well below
what the charge count says, landing below the reserve or going below it on the way,
the point of no return within five minutes, next legs that cannot be flown, no
measured wind (below), and battery monitors that look wrong: the solar one missing,
the two the wrong way round, or one that reads nothing or backwards. With the solar
monitor missing the page goes on without it, and the charge shown is too low by what
the cells put in. Without the propulsion monitor there is no page, and the error
says which monitors there are.

## When the link or the laptop drops out

- **No telemetry**: the header counts the seconds since the last message. The page
  keeps the last state, and the battery count catches up when the link
  returns, from the monitor's own energy count. The charts leave the gap out. An alarm
  says when most of the last five minutes is missing (messages over 3 s apart).
- **The tool or the laptop restarted**: start it again with the same command. With
  the same `--record` file it goes on from the flight so far, with the battery
  counted from takeoff. Without `--record`, it starts from the
  voltage under load.
- **The autopilot restarted**: its clock and energy count start again, so the page
  does too, with an alarm for two minutes and the charge taken from the voltage.

## When there is no measured wind

The best airspeeds and the prediction need the wind. If the aircraft has given
no wind estimate for 10 s, an alarm says so and what is used instead, and both
number cards carry a red "no wind estimate now" line. What is used, in this order:

1. ArduPilot's wind of the last ten minutes, if it gave one (with a forecast,
   blended into the forecast ahead, as usual);
2. the forecast wind, with `--forecast`;
3. calm air. Do not fly the best airspeed to a waypoint or home on this if there
   is any wind: into a headwind the right speed is faster than the one shown,
   and the battery at the end can be too hopeful.

ArduPilot sends a wind of exactly zero until it has an estimate, so the tool
takes exactly zero as no estimate. Expect the alarm on the ground and just
after takeoff. If it stays once the aircraft is flying, check that WIND is in
the telemetry (Mission Planner's MAVLink Inspector, Ctrl-F).

## Reading the two performance charts

With the motor running, the battery power is the only measurement, and it
measures drag and propulsion together. So:

- a **glide** bin (motor off for the whole 10 s) measures the drag directly
  from the loss of height and speed (filled diamonds);
- a **powered** bin's CD is the propulsion model's thrust for the measured
  power (dots). It is only as good as the propulsion model;
- the **efficiency** is the thrust power the polar's drag needs over the
  measured battery power. It is only as good as the polar.

If the powered CD goes up and the efficiency goes down together, something
needs more power, but these charts can't say whether it is the drag or the
propulsion. A glide tells them apart. On MACE0, glides with the prop
freewheeling rather than folded read about 0.006 high in CD; the telemetry
does not say which it was. Rising air reads as lower drag and sinking air as
higher, so in thermals or wave the 10 s bins scatter widely (MACE0's Kenya
flight: the interquartile range is 0.7-1.6 x the model in 10 s bins). Watch the
median, not single bins. Grey crosses are bins outside the polar's CL range.

## Setting up

On the field laptop (Windows or Linux), once, with internet:

```sh
git clone --recurse-submodules https://github.com/ThomasDavid0/AircraftDesign
cd AircraftDesign
uv sync --all-extras
```

After that it needs no internet: the page serves its own scripts.

### The aircraft file

A small JSON file (paths relative to it). MACE2's is
`local/mace2/mace2_aircraft.json`, made from its dimensions, and
`acdesign-fit` writes one with the model fitted to the logs
([flight_test.md](flight_test.md)). `examples/sitl/sitl_aircraft.json` is another:

```json
{
  "model": "mace2_model.json",
  "waypoints": "todays_mission.waypoints",
  "battery": {"cells": 4, "capacity": 10.0, "resistance": 0.03, "chemistry": "li-ion", "reserve": 0.2},
  "propulsion_batteries": [0],
  "solar_batteries": [],
  "airspeed_scale": 1.0,
  "mass": 4.2
}
```

- `model`: the performance model (`PerformanceModel.save`).
- `waypoints`: the mission as saved from Mission Planner (`.waypoints`). Give it:
  the mission only comes through the telemetry if Mission Planner downloads it
  after the stream to the tool has started. `--waypoints FILE` overrides it.
- `battery`: capacity in Ah, the pack's resistance in ohms, `lipo`, `li-ion`
  or `flat`, and the state of charge to land with.
- `propulsion_batteries` / `solar_batteries`: which battery monitors (0 is
  BATT, 1 is BATT2, ...) carry the load and the solar input.
- `airspeed_scale`: true over logged airspeed, if ARSPD_RATIO is known to be off.
- `temperature_offset`: how much warmer the air is than the standard atmosphere, in degrees C.
- `mass` (kg): the take-off mass, if not the model's.
- `props`: `{"n": 1, "diameter": 0.47}` (m), for `acdesign-fit`.
- `unconfirmed`: what is still a placeholder; the page shows it in red.
- `scripts`: `{"1": "circles"}` for NAV_SCRIPT_TIME items flown by a Lua script.

## Connecting to the telemetry

The telemetry radio belongs to Mission Planner; the tool takes a copy over UDP.

1. In a terminal in the repository, start the tool:

```sh
uv run acdesign-live --aircraft path/to/aircraft.json --listen udpin:0.0.0.0:14555 --record flight.tlog
```

2. Connect Mission Planner to the aircraft as usual.
3. In Mission Planner, press **Ctrl-F**, click **MAVLink**, choose **UDP Client**,
   host `127.0.0.1`, port `14555`, and leave **Write** unticked (so nothing
   can come back to the aircraft). Keep that window open: closing it stops the
   copy. Mission Planner keeps UDP 14550 for its own auto-connect, which is why
   the tool is on 14555.
4. Open <http://127.0.0.1:8050> in a browser, full screen (F11). It refreshes
   every 2 s. The header shows how long ago the last message came.

Use `--record`, with a new file name for each day. Start the tool before takeoff if you can: the battery's starting charge is read
from the voltage at rest. Started in flight, it reads it from the voltage
corrected for the current, which is less certain, and says so.

`--record` keeps what arrived as a .tlog, so the flight can be replayed
afterwards. The mirror only forwards while Mission Planner has a link: after
the aircraft reboots, reconnect Mission Planner. On Windows, allow Python
through the firewall for UDP if asked.

Other ways to feed `--listen`:

- **MAVProxy** sharing the radio: run
  `mavproxy.py --master=COM5 --baudrate 57600 --out=udpout:127.0.0.1:14550 --out=udpout:127.0.0.1:14555`;
  Mission Planner auto-connects on 14550 and the tool listens on 14555.
- **SITL**: `python examples/sitl/sitl_live.py fly` sends SITL's telemetry to
  14550 (no Mission Planner on that laptop), so `--listen udpin:0.0.0.0:14550`.

To see the page on a tablet or another laptop on the same network, add
`--host 0.0.0.0` and open `http://<this laptop's address>:8050` there.

## Replaying a flight

The same page on a recorded flight, through the same path as live telemetry:

```sh
uv run acdesign-live --aircraft examples/sitl/sitl_aircraft.json --replay examples/sitl/logs/sitl_live_20261214_104947.bin --speed 10
```

- `--replay` takes a Mission Planner `.tlog` or a DataFlash `.bin` (turned into
  the telemetry ArduPilot would have sent).
- `--speed` is times real time; `--start` skips that many seconds in.
- `--udp-out host:port` also sends the replayed stream on, to test a listener.

## Other options

- `--forecast auto` (or a cached forecast file): wind, air and cloud ahead from
  Open-Meteo for the prediction, and the wind for the best airspeeds while the
  aircraft gives none; fetch it with internet before going out (the day before
  will do), and the cached copy is used offline.
- `--predict-every 5`: seconds between predictions.
- `--port 8050`: the page's port.
- `--no-dash`: print a summary every 10 s instead of serving the page.

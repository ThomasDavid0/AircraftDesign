---
state: needs-check
code: branch
next: "User: review the pull request (it goes on top of 13), and set AIRSPEED_MIN and AIRSPEED_MAX to hold the card's airspeeds"
updated: 2026-12-26
where: "branch claude/project-thread-pgjn85, based on claude/project-thread-crzk08"
---

# Independent review of the MACE2 flight-test tooling

A review of pull request 13, and of the live tool and mission model it relies on,
by someone who had not written them, looking for errors that would mislead in the
field or in planning. The numbers are for the placeholder MACE2.

## Found and fixed

- **Dense air**: the propulsion table stopped at the ISA's sea-level density. On a
  cold or high-pressure day near sea level the predicted model gave no power at
  all, and nothing said so in flight. It now starts at 1.48 kg/m^3 (both predicted
  models regenerated: nothing else in them changed), and the live page alarms if
  the model gives no power.
- **Landing charge on the live page**: the headline, chart and alarms used the
  model's likely power even when the aircraft was drawing 1.5 times that. They now
  use the measured power after five minutes.
- **Missing alarms**: lost telemetry, battery voltage well below the charge count,
  and going below the reserve on the way.
- **Battery count**: it counted energy at the terminals, so it left out the
  charging and resistance losses and read 3 points high after a simulated 8 h solar day.
- **Prediction on the ground**: it was made for when the tool was started, not now.
- **Best airspeed**: could be as low as 1.15 times the stall speed, below the tool's
  own stall margin in a 30 degree bank. The floor is now 1.25, as on the card.
- **Commanded airspeeds**: ArduPlane ignores one outside AIRSPEED_MIN to
  AIRSPEED_MAX. The check now fails on it, and the card says what to set.
  Ground-speed commands were simulated as airspeeds.
- **Airspeed scale**: the check, card and February plan ignored the aircraft file's.
  The fit now says how to carry a new one forward, and can take the air temperature.
- **Motor limit**: taken from the peak power, so from the spin-up; now the median
  at sustained full throttle. The check says when there is no limit.
- **Unflown model**: the check and card also fly the mission at twice the power.
- LIM_ROLL_CD (firmware before 4.5) was not read, so the bank limit was taken as 45 degrees.

## Found and fixed in the simulated test day's changes

- **Battery change out of contact**: switched on again and heard only once its clock
  was past the last flight's, the aircraft was taken as still on that flight, with
  its battery count and sun. A `.tlog` like that was not split. Both now also
  compare the aircraft's clock with the laptop's.
- **Sparse telemetry**: a flight heard only every few seconds, or just after a dropout
  through takeoff, stopped the live page updating. It goes on, and an alarm says when most
  of the last five minutes is missing.
- **No GPS fix yet**: without a mission file, home and the sun could be set at 0, 0 for
  the whole flight.
- **Monitors the wrong way round**: a draggy aircraft under cloud raised that alarm with
  the monitors right. The solar monitor now also has to follow the modelled load.
- **`acdesign-fit`**: a few seconds on the bench in a `.tlog` lost its other flights;
  low solar was blamed on the cells when the monitor was missing or dead;
  `--freewheeling` takes a split file's name.
- **Airspeed scale over several flights**: one too short to measure its own was fitted
  uncorrected beside the corrected ones, and halved the advice on ARSPD_RATIO. It now
  takes the other flights' scale. Found in SITL, as was a prediction error shown
  for the first seconds after switching on.
- **Power alarm after a dropout**: it averaged the last 300 s of samples, not of time, so it
  could reach back to an older leg and say "below the model" with the aircraft above it. Also from SITL.

The battery change out of contact was then flown in SITL on this branch, with and without
the live tool restarted in between, and both handle it.

## Checked by hand and right

Lift, drag, thrust and momentum power in level flight, a climbing turn and at
6000 m; stall speed; wind triangle and crab signs; the sun's position, irradiance
and power on the cells, and their sign with bank; telemetry units.

## Left open

- The fitted motor limit is held at every height, but a prop takes less power in
  thin air, so climbs at 6000 m are predicted too well. The report says so. It needs
  a full-throttle climb over a range of heights.
- MACE0's airspeed scales of 1.03-1.07 were estimated with standard-atmosphere
  temperatures. Air 15-20 degrees warmer, as is likely in Kenya, would by itself give
  1.03-1.035. Refitting needs the logs and the temperatures on the days.
- CLmax, so every stall speed here, is a prediction until the shakedown flight.

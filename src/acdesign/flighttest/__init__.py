"""Flight testing an aircraft with the performance and mission tools:

- `cards` (acdesign-cards): the test airspeeds, what the model expects at each,
  and a calibration mission to fly;
- `check` (acdesign-check): whether the field laptop, the aircraft file, the
  mission and the forecast are ready, before going out;
- `fit` (acdesign-fit): after a flight, the logs against the model, and the
  model fitted to them;
- `rehearse` (acdesign-rehearse): made-up telemetry of the test flights, to
  practise all of it on the field laptop.

They take the aircraft file of the live tool (live.monitor.Aircraft).
docs/flight_test.md is the procedure.
"""

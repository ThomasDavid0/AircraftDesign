"""ArduPilot flight logs, read through PyFlightCoach (ardupilot_log_reader and
flightdata): reading them, the flight state on one time base, and
the steady windows the performance model is fitted to."""

from .reader import EXTRA_COLUMNS, EXTRA_TYPES, FlightLog
from .segments import WindowRules, steady_windows
from .state import LogSetup, estimate_airspeed_scale, flight_state

__all__ = [
    "EXTRA_COLUMNS",
    "EXTRA_TYPES",
    "FlightLog",
    "LogSetup",
    "WindowRules",
    "estimate_airspeed_scale",
    "flight_state",
    "steady_windows",
]

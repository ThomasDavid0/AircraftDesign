# AircraftDesign

`acdesign` is a Python library for defining aircraft and estimating their
performance: wing geometry, an AVL interface for trim and induced drag, UIUC 2D
airfoil polars for profile drag, an itemised drag build-up, propulsion and solar
power models, and mission numbers (climb, endurance, solar-assisted endurance).
The worked cases are the MACE solar planes in `examples/solar_plane/`.

The repository is public on GitHub (ThomasDavid0/AircraftDesign).

## Repository map

| Location | Responsibility |
| --- | --- |
| `src/acdesign/aircraft/` | `Aircraft`, `Wing`, `WingPanel`: geometry, AVL input, trim and drag sweeps |
| `src/acdesign/airfoils/` | `Airfoil` and `UIUCPolar`: UIUC coordinates and LFT/DRG polar tables |
| `src/acdesign/avl/` | Running AVL, its keywords and parsing its output |
| `src/acdesign/performance/` | Drag items and flight calibration (`drag.py`), bodies (`aero.py`), propeller and propulsion system |
| `src/acdesign/flightlog/` | ArduPilot logs through PyFlightCoach: `FlightLog`, `flight_state` (from any flightdata `Flight`), airspeed calibration, steady windows |
| `src/acdesign/mission/` | Mission environment (air, wind, sun), forecasts (Open-Meteo, cached for offline use), battery, `.waypoints` and scripted paths (`Pattern`), simulator, feasibility, Monte Carlo, optimisation, replay |
| `src/acdesign/live/` | The live tool: telemetry sources and replay, state estimate, forward prediction, model residual, Dash page (`acdesign-live`) |
| `src/acdesign/flighttest/` | Flight testing: test cards and a calibration mission (`acdesign-cards`), the pre-flight check (`acdesign-check`), made-up flights to rehearse with (`acdesign-rehearse`), logs against the model and the model fitted to them (`acdesign-fit`); procedure in `docs/flight_test.md` |
| `src/acdesign/solar_wing.py` | Wings tiled with solar cells, and the mission arithmetic |
| `src/acdesign/atmosphere.py` | Standard atmosphere, including viscosity |
| `src/acdesign/data/` | Package data: atmosphere table, AVL keywords, UIUC airfoils and polars, mass budget |
| `examples/solar_plane/mace0/` | MACE0 model and its comparison with flight tests |
| `examples/solar_plane/mace2/` | MACE2 as built (`mace2_as_built.toml`, placeholders only, and the files made from it for the flight-test tools; the real ones are in the ignored `local/mace2/`); design options 1-3, their sweeps and the performance summary |
| `examples/sitl/` | ArduPlane SITL: calibration flight and fit, the SITL mission and a Lua scripted path against their predictions, telemetry out for the live tool; `sitl_test_day.py`: the flight-test procedure's flights with dropouts, restarts and wrong battery monitors |
| `examples/february/` | A February mission at the stand-in Chile site: feasibility, Monte Carlo and an optimised plan |
| `examples/f3a/` | F3A aerobatic model in AVL |
| `tests/` | pytest suite |
| `docs/` | Reviews, plans, tasks and the work board |
| `avl/` | AVL binaries |
| `packages/` | PyFlightCoach libraries as git submodules (FlightData, ArdupilotLogReader, geometry) |

## Environment

- The environment is uv: `pyproject.toml`, `uv.lock` and `.python-version`
  (3.13). Set it up with `git submodule update --init` and
  `uv sync --all-extras`; run everything with `uv run`.
- AVL defaults to the binary in `avl/` (Linux, Windows). `.env` can set `AVL_PROGRAM` and `AVL_WORKSPACE`; variables set in the shell win.
  Each example writes its AVL files to its own workspace folder, built from the
  script's folder, so scripts run from any working directory.
- Run the tests and lint from the repository root:

```sh
uv run pytest -q
uv run ruff check src tests
```

## PyFlightCoach libraries

`packages/` holds three PyFlightCoach libraries as git submodules: FlightData
(`flightdata`), ArdupilotLogReader (`ardupilot_log_reader`) and geometry
(`pfc-geometry`). Under uv they are installed editable from there; a plain pip
install takes their PyPI releases, at the floors in `pyproject.toml`.

- Change them where a change is general flight-data handling rather than
  aircraft performance (log and telemetry reading, `Flight`, `State`,
  `Environment`, geometry).
- A submodule is a separate repository: work on a branch inside it, run its own
  tests, commit and push there, then commit the new submodule pointer here.
  Never leave this repo pointing at a submodule commit that is not pushed.
- Before `main` here relies on a library change, it has to be merged in that
  library, released to PyPI, and its floor raised in `pyproject.toml`.
- The same libraries are also checked out in FCScoreDev; changes reach it
  through GitHub.
- The Python libraries stay in public development (the aerobatics work has
  moved to private Rust versions, but these are kept current). If a push to
  one is refused by a "frozen" ruleset, ask the user to lift it; don't work
  around it.

## Implementation conventions

- AVL axes: x aft, y right, z up. Keep units SI, with angles in radians inside
  the library unless a name or docstring says degrees.
- Drag is a build-up: profile drag per panel from the polar its surface condition
  picks, AVL induced drag, `DragItem`s with a likely value, a low-high range and a
  source, and a `FlightCalibration` term kept apart from the prediction. Do not
  add an unexplained lump to make numbers match; add an item with a source, or
  fit the calibration term to flight data and say so.
- Lookups outside the polar data, and AVL runs that fail or do not trim, must be
  flagged or raise, never pass silently.
- Library code returns results or raises and logs with `loguru`; printing belongs
  in examples.
- A change that moves the MACE2 or MACE0 numbers should regenerate the affected
  sweeps and `aircraft_performance_summary.md` in the same piece of work, and say
  by how much the numbers moved.
- Do not commit generated AVL workspaces or marimo session files.
- The repo is public. Raw flight logs and flight-test data from work projects
  (`~/projects/work/MACE`) stay out of it unless the user has said they can go in.
  Real dimensions, test sites and fitted models go in `local/`, which git ignores.
- Prefer root-cause fixes over workarounds, and keep validation runs short.

## Branches

- `main` is the shared branch. Work happens on a branch off `main` and merges
  back when the user has looked at it. Never push to `main` without the user's
  go-ahead.
- Commit finished work and push its branch as you go; the user's machine is not
  reliable. Stage files by name.

## Tracking work

`docs/STATUS.md` is the board of all work. It is generated by
`scripts/status_board.py` from the header at the top of each file in
`docs/plans/`, each `docs/plans/*/README.md` and `docs/tasks/`. The header is the
current state; status lines further down a plan are history. Streams of work live
in the GitHub project "AircraftDesign streams" (ThomasDavid0, user project): each
is an issue in AircraftDesign labelled `stream`, with Status Now, Next, Later,
Parked or Done. The user owns the list, Status and order; items stay in the
headers. `docs/streams.toml` caches the project and holds each stream's `next`,
`where` and `items`; `scripts/streams_sync.py` (`pull`, `push`, `new`; local only,
needs the `project` scope on `gh`) keeps the two in step, and the board shows Now
streams in full and the rest as "Other streams". More than four Now streams only
warns. The `/board` skill reports the board and starts, finishes, parks and adds
items.

```
---
state: needs-check
code: branch
next: "One line: what has to happen next, and who does it if unclear"
updated: 2026-12-07
where: "Optional: the branch or worktree holding the work"
---
```

- `state`: `needs-decision` and `needs-check` are waiting on the user;
  `in-progress` and `ready` are for an agent; then `parked` and `done`.
- `code`: the furthest the work has reached: `none`, `branch` or `main`.
- When you start, finish, merge or park work, update its header, run
  `python3 scripts/status_board.py` and commit both with the work. Resolve a
  conflict in `docs/STATUS.md` by running the script again.
- Every piece of work that outlives a session needs a plan, or a short file in
  `docs/tasks/` if it needs no plan. Do not track status in agent memory.

---
state: needs-check
code: branch
next: "User: look over branch propulsion-model and say whether to merge it; the MACE0 gap is left as a warning, to revisit with the real hardware"
updated: 2026-12-07
where: "branch propulsion-model, worktree ~/source/worktrees/propulsion-model"
---

# Propulsion model: real propeller data and a motor model

## Why

`EmpiricalPropeller` returns `T·V / 0.6` and `FactorMotor` divides by 0.85, so every
power figure is the thrust power divided by 0.51. Diameter, pitch, rpm, altitude and
the motor have no effect (performance_pipeline_review.md §2.1). This is the largest
uncertainty left in the power figures, and the MACE2 summary's band leaves it out.

A fixed efficiency also gets the trend wrong, not just the level. Momentum theory puts
an upper limit on a propeller's efficiency, and that limit depends on the disk
loading. This is a rough check at 6000 m (ρ = 0.66 kg/m³), using the thrust implied
by the current sweeps. The "realistic" column is 0.85 of the ideal value, which is
optimistic for a small prop at low Re:

| Option, prop | Condition | Thrust | Ideal η (momentum) | Realistic prop η |
| --- | --- | ---: | ---: | ---: |
| 1, 16×10 | Climb, 11 m/s | 21.8 N | 0.61 | ≈ 0.52 |
| 1, 16×10 | Level, 20 m/s | 7.7 N | 0.91 | ≈ 0.77 |
| 2, 21×12 | Climb, 12 m/s | 26.9 N | 0.69 | ≈ 0.59 |
| 2, 21×12 | Level, 20 m/s | 9.5 N | 0.93 | ≈ 0.79 |
| 3, 16×10 | Climb, 12 m/s | 25.0 N | 0.62 | ≈ 0.52 |

Times a motor efficiency of about 0.8, climb comes to 0.42–0.47 overall rather than
0.51, and cruise could come to 0.6 or more if the prop is matched to it. The climb
uses about 40% of option 1's usable battery (4.9 of 12.2 Ah), so if this is right the climb energy is about
10–20% too low and the cruise power is too high. The figures above are an upper
bound, not a prediction, but they show that:

- the size of the prop changes the climb energy: option 2's 21-inch prop is clearly
  better in the climb, and the current model cannot show this;
- a fixed-pitch prop matched to the climb is off-design in the cruise, and the
  other way round. Picking the pitch is a real trade, and the model has to show it.

The MACE0 powered flights give one measured point. With the current drag model, the
overall efficiency (electrical power to thrust power) is about 0.47 at sea level,
12–20 m/s, with two 12×6 props (mace0_flight_test_m.py §10). Whatever is built
should reproduce that to within its own band.

## Proposed model

### Propeller: Ct and Cp against J and Re

A table of thrust and power coefficients, $C_T(J, Re)$ and $C_P(J, Re)$, for one
named prop, with $J = V/(nD)$. Re is the blade Reynolds number at 75% radius.

- **Solving for the operating point.** Given the thrust, airspeed and atmosphere,
  find $n$ such that $C_T(J, Re)\,\rho n^2 D^4 = T$ with a bracketed 1-D root find
  at each point. That gives rpm, torque $= C_P \rho n^2 D^5 / 2\pi$, J and
  $\eta = J C_T / C_P$.
- **Altitude.** The published tables are at sea level, one per rpm, so each rpm
  stands for a blade Re. At altitude, look up the table at the sea-level rpm with the
  same blade Re: $\text{rpm}_{eq} = \text{rpm} \cdot (\rho/\mu) / (\rho_0/\mu_0)$. At
  6000 m this is about 0.6 × the actual rpm, so the low-Re loss is included. Tip
  Mach stays below 0.5, so Mach effects are left out.
- **Outside the data.** If J or the equivalent rpm is outside the table, return NaN
  and a flag, as the airfoil polars do. If no rpm gives the thrust (the prop can't
  produce it), raise.
- **Interpolation.** Linear in J within each rpm table and linear in log(Re)
  between tables, the same way as the airfoil polars.

### Motor: Kv, Rm, I0

The standard first-order DC motor, with SI Kv ($K_v$ in rad/s per V):

$$I = I_0 + Q K_v, \qquad V = I R_m + \omega / K_v, \qquad P_{elec} = V I / \eta_{ESC}$$

- Inputs: Kv, Rm (winding plus ESC and wiring), I0 at a reference voltage, ESC
  efficiency (0.95 by default), the pack voltage under load, and the current limit.
- **Flags.** If the voltage needed is above what the pack gives under load, the rpm
  can't be reached. If the current is above the limit, the motor will overheat. Both
  are flagged, not passed silently. This is the check the review asked for: whether
  the climb rpm at 6000 m is reachable.
- I0 is held constant with rpm. QPROP's motor model makes I0 grow with rpm, but the
  data to fit that won't be available for most motors.

### Propulsion system

`PropulsionSystem(propeller, motor, n, battery)` returns a DataFrame rather than a
single power: electrical power, rpm, J, prop η, motor η, current, voltage and a
`feasible` flag. `Aircraft` and `assess_solar_performance` keep using the power
column, and the sweep CSVs gain rpm, η and feasible columns.

### Uncertainty

Each prop gets a low-likely-high efficiency band. The high end is the published table.
The low end comes from measured data on a similar prop, or a fixed derating if there
is none (to be set when the data is in). The motor's range comes from Rm and I0
±20%. Drag and efficiency are independent, so their relative ranges are combined
root-sum-square into the power band. The drag-only columns stay so both stay visible.

## Decisions (user, 2026-12-07)

1. **The actual hardware: still open.** The user will confirm which props and motors
   MACE0 flies and which MACE2 would use (tracked in
   [propulsion-hardware.md](../tasks/propulsion-hardware.md)). Until then, build with
   nominal hardware: APC Thin Electric props of the named sizes (12×6E for MACE0,
   16×10E, and the nearest APC E size to 21×12) and catalogue motors sized to the
   climb power, marked as placeholders. The MACE0 check (step 6) waits for the real
   hardware.
2. **Prop data: APC's published files, with UIUC measured data as a check.** The
   Mejzlik tables came from the manufacturer. Take all of this data with a pinch of
   salt: the band should be wide, with the low end set from measured data or a
   derating, and the summary should say the propulsion figures are uncertain.
3. **Data in the repo.** The Mejzlik tables stay out, and are removed from
   `src/acdesign/data/propellers/` (they are still in git history). APC's files are
   public downloads from their website, so the few converted tables we use can be
   committed with their source and date.
4. **The old models: agreed.** Remove `EmpiricalPropeller` and `LookupPropeller`. Keep
   `ConstantPropeller` and `FactorMotor` as an explicit fixed efficiency.
5. **The band: agreed.** The propulsion range goes into the power band, combined with
   drag root-sum-square, and the drag-only columns stay.
6. **Scope: agreed.** Model the props named in each option. A prop and pitch sweep in
   the MACE2 explorer is a separate item later.

## Built (2026-12-07, branch propulsion-model)

The user asked for a simpler model too, for preliminary design and when the
hardware is not known. That is what MACE0 and MACE2 use for now.

- **`MomentumPropeller(diameter, pitch=None)`**, the preliminary-design prop:
  momentum theory times a profile efficiency k, shaft power T (V + v_i) / k.
  k is 0.80 (0.68-0.84): APC's 12x6E, 16x10E and 21x13E tables at sea level and
  6000 m, 11-30 m/s, 4-25 N give k a median of 0.79 and a 90th percentile of
  0.84; 0.68 is the 10th percentile and also 0.80 x 0.85 (the allowance for
  APC being optimistic). With a pitch it estimates rpm from the blade angle at
  75% radius, blade_alpha = 2 deg fitted to the same points: 15% rms, 40% worst.
  It has no off-design loss, so it is optimistic for a prop far from its pitch,
  but for the MACE2 props it gives power within 3% of the APC tables from 11 to
  30 m/s.
- **`TablePropeller.load("16x10E")`**: APC tables in
  `src/acdesign/data/propellers/apc_*.csv` (12x6E, 16x10E, 21x13E; APC has no
  21x12E), equal-Re lookup at altitude, NaN and `prop_in_range` False outside
  the tables. Low end: Cp / 0.85.
- **`DCMotor(kv, rm, i0, ...)`** with voltage and current flags, and
  **`FactorMotor`** with a (low, likely, high) range and an rpm flag in place of
  its old exponential penalty. `EmpiricalPropeller` and `LookupPropeller` are
  gone.
- **`PropulsionSystem.operate`** returns the operating point (rpm, J, prop and
  motor efficiency, current, voltage, `feasible`); `power_band` gives
  `power_drag_*`, `power_prop_*` and the root-sum-square `power_low/high`.
  `Aircraft.calculate_design_point` and `mace2_design.with_power` use it, and
  `assess_solar_performance` takes `propulsion_end` and returns the climb rpm,
  efficiencies and `climb_feasible`. `mace2_design.mission` combines the drag
  and propulsion ends figure by figure.
- **MACE2**: momentum prop (16x10, 21x12, 16x10) and motor 0.85 (0.80-0.88,
  placeholder) through `mace2_design.propulsion`, which the option scripts now
  use; `prop_table` picks an APC table instead. Sweeps and
  `aircraft_performance_summary.md` regenerated from the existing drag columns
  (no AVL rerun; the drag code did not change). Level-flight power fell 8-20%,
  climb power rose 8-16% (option 1 470 -> 542 W, 2 632 -> 683 W, 3 589 -> 681 W),
  the climb speed rose 1 m/s for options 1 and 3, max solar speed rose
  1.6-1.8 m/s and the 20 m/s endurance 1-8 min. The bands are much wider.
- **MACE0**: two 12x6 momentum props, motor 0.85 (0.80-0.88); its sweep power
  fell about 21%.

### The MACE0 gap: needs a decision

At sea level and 10-24 m/s the model gives MACE0 an overall efficiency of about
0.65 (prop 0.76 x motor 0.85). The powered flights gave about 0.47 against the
drag model of the time (mace0_flight_test_m.py §10, local), and 0.52 is the
bottom of the model's own range.

**Rerun with today's drag (2026-12-07).** The §10 energy balance,
η = (D V + Ė) / P over the same 47 steady 8 s windows, with D from today's
`mace0.py` sweep (tripped wing polar, drag items, no calibration). The windows
were rebuilt from the local samples; with the old drag this gives 0.49 against the
notebook's 0.475, close enough that the windowing matches. Only 0.5% of samples
are above the sweep's cl (0.56), and extending the drag curve there changes
nothing.

| | Overall η | Measured / model power |
| --- | ---: | ---: |
| Flown, today's likely drag | 0.47 | |
| Flown, today's drag low / high end | 0.43 / 0.51 | |
| Model, same thrust (likely) | 0.65 | 1.37 |
| Model, high-power end | 0.52 | 1.10 |

Today's drag is up to 9% lower than the old model at 12-16 m/s but about the same
above 20 m/s, where most of the energy went, so the flown efficiency is unchanged
at 0.47. Measured power is 1.37x the model's likely power, and above even its
high-power end. Fitted as one installed factor (model power / measured power,
summed over the windows) it is 0.73; it is 0.66 or 0.79 with the drag at the ends
of its range, and the per-window values scatter widely (interquartile range
0.59-0.94). By speed, the flown η is about 0.2-0.35 at 11-14 m/s (light thrust,
2-4 N, so the motors and ESCs run far below their design point), 0.45-0.55 at
15-20 m/s and 0.6 at 21 m/s. That pattern points to part-load motor and ESC
losses (I0, idle current) more than to the props, which the DC motor model would
show once the motors are known. The MACE2 figures are probably optimistic too.
Other possible causes: slipstream drag on the wing and pod, and real props below
APC's computed figures. Options:

1. Leave it, and say in the summary that the figures are optimistic (as now).
2. Add an installed-efficiency calibration fitted to the MACE0 flights (0.73,
   0.66-0.79 across the drag range), kept apart from the prediction like the drag
   `FlightCalibration`, and decide whether it applies to MACE2.
3. Set the low end of the propulsion range from the flights, so the band
   includes them.

**Decision (user, 2026-12-07): option 1 for now.** The figures stay as the model gives
them, with the warning in the MACE2 summary; the gap is to be considered again later,
when the hardware is known.

The real hardware (tasks/propulsion-hardware.md) would narrow this down: with Kv,
Rm and I0, the `DCMotor` model can be checked against the low-speed windows,
where the gap is largest.

## Steps as planned

1. Get the prop tables and motor data for MACE0 and the MACE2 options, convert them
   to one CSV format (J, Ct, Cp, rpm, with the source in a header line), and load
   them with `importlib.resources`.
2. `PropellerTable` with the operating-point solver, the Re lookup and the flags.
3. `DCMotor` with the voltage and current flags.
4. `PropulsionSystem` returning the DataFrame. Update `Aircraft`, `solar_wing.py`,
   `mace0.py` and `mace2_design.py`.
5. Tests: a table read back unchanged, the solver against a worked case, the motor
   against a datasheet point, and the out-of-range, unreachable-rpm and
   over-current flags.
6. MACE0 check: done with the preliminary model and today's drag (above: 0.65
   modelled, 0.47 flown); to repeat with the real hardware. The model's overall η along
   the powered windows, against the 0.47 from the flights. The flight data stays local, and only the comparison numbers
   go in the repo, as now. It depends on the drag model, so it uses the drag that is
   on main at that point.
7. Regenerate the MACE2 sweeps and `aircraft_performance_summary.md`, and say how
   far climb power, capacity used and endurance moved.

## Not in this item

- Drag of a stopped prop (folded ≈ 0, freewheeling about 0.004 m² per 12×6,
  mace0_flight_test_m.py §13) and drag from the slipstream. They belong in the drag
  build-up as `DragItem`s.
- Battery voltage sag and capacity at low temperature (review §2.6). The motor model
  takes the pack voltage under load as an input.

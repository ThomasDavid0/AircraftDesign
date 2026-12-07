---
state: needs-decision
code: none
next: "User: answer decisions 1-6 (hardware, data source, data in the repo); then an agent builds it"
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

## Decisions for the user

1. **The actual hardware.** What props and motors does MACE0 fly (make, model, or
   Kv/Rm/I0)? Are MACE2's 16×10 and 21×12 particular props (APC E, a folding prop,
   Mejzlik), and which motors? The MACE0 check can't be done without its hardware.
   Without MACE2 choices I would use catalogue motors sized to the climb power.
2. **Where the prop data comes from.** I recommend **APC's published performance
   files**: they cover most sizes at many rpm, which is what the Re lookup needs. They
   come from APC's own blade-element code, not a wind tunnel, so use the UIUC
   propeller database's measured data on a similar prop as the low end and as a
   check. QPROP is only worth it for a prop with no published data and known
   geometry, such as a custom folding prop. The two `mezjlik_*.csv` tables already in
   the package have no source and are at one rpm. Do you know where they came from?
3. **Putting the data in the repo.** The repo is public. The APC and UIUC files are
   free to download, but they are someone else's data. Either commit the few tables
   we use, converted, with the source and date (as the UIUC airfoils are now), or
   commit a fetch script and keep the tables out. I recommend committing them, but
   it's your call.
4. **The old models.** Remove `EmpiricalPropeller` and `LookupPropeller`.
   `LookupPropeller` gets replaced, and `EmpiricalPropeller` looks like a prop model
   but isn't one. Keep `ConstantPropeller` and `FactorMotor` as an explicit fixed
   efficiency for BUDDI and early sizing. I recommend this.
5. **The band.** Add the propulsion range to the power band in the summary, combined
   with drag root-sum-square, with the drag-only columns kept. I recommend this.
6. **How far this item goes.** I recommend modelling the props named in each option
   only, and adding a prop and pitch sweep to the MACE2 explorer as a separate item
   later. The other way is to choose the prop for each option within this item.

## Steps, once decided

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
6. MACE0 check: the model's overall η along the powered windows, against the 0.47
   from the flights. The flight data stays local, and only the comparison numbers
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

# Aircraft Performance Summary

From `assess_solar_performance` on the 6000 m airspeed sweeps in `mace2_option*.csv`. Each figure is the likely value, with the range in brackets: the drag range and the propulsion range combined root-sum-square (`power_low` and `power_high` in the sweeps; `power_drag_*` and `power_prop_*` hold each on its own).

| **Group** | **Parameter** | **Condition** | **Option 1** | **Option 2** | **Option 3** |
|---|---|---|---:|---:|---:|
| **Aircraft** | Mass | — | 8.0 kg | 11.0 kg | 10.0 kg |
|  | Wingspan, $b$ | — | 4.58 m | 5.88 m | 4.97 m |
|  | Wing area, $S$ | — | 2.18 m² | 2.79 m² | 2.38 m² |
|  | Aspect ratio, AR | — | 9.63 | 12.39 | 10.39 |
|  | Battery | — | 6S 17.4 Ah: 6 × 6S 2900 mAh in parallel (6S6P), 2.2 kg | 10S 15 Ah: 6 × 5S 5000 mAh, 2 in series × 3 in parallel (10S3P), 3.38 kg | 6S 17.4 Ah (pack layout not specified) |
| **Solar** | Solar panels | — | 92 | 124 | 100 |
| **Airspeed** | Landing | 4000 m, CL 0.7 | 11.21 m/s | 11.61 m/s | 12.00 m/s |
|  | Max. solar | 6000 m | 19.29 m/s (17.18–20.53) | 20.24 m/s (18.15–21.51) | 19.09 m/s (16.79–20.42) |
| **Climb** | Climb speed (min. power) | 6000 m | 12 m/s | 12 m/s | 13 m/s |
|  | Climb power | 2000 m in 15 min, no sun | 542 W (496–677) | 683 W (625–854) | 681 W (623–859) |
| **Propulsion** | Propeller | — | 16×10 | 21×12 | 16×10 |
|  | Climb rpm | 6000 m, climb speed | 5044 | 4006 | 5452 |
|  | Climb efficiency, prop × motor | 6000 m, climb speed | 0.52 × 0.85 | 0.56 × 0.85 | 0.52 × 0.85 |
| **Energy** | Capacity used | 2000 m in 15 min, no sun | 5.64 Ah (5.17–7.06) | 4.27 Ah (3.91–5.34) | 7.09 Ah (6.49–8.95) |
|  | Cruise capacity remaining | To 30% reserve | 6.54 Ah (5.12–7.01) | 6.23 Ah (5.16–6.59) | 5.09 Ah (3.23–5.69) |
| **Endurance Post Climb** | No-sun endurance | 6000 m, 20 m/s | 38 min (23–46) | 50 min (32–60) | 27 min (13–34) |
|  | No-sun endurance | 6000 m, 30 m/s | 13 min (8–16) | 17 min (11–21) | 9 min (5–12) |
|  | Solar-assisted endurance | 6000 m, 30 m/s | 19 min (10–25) | 26 min (15–35) | 14 min (6–19) |

## Assumptions and data limits

- Drag is an a-priori build-up with no flight calibration. The main wing and tailplane are covered in cells, so their profile drag uses tripped polars: SG6041T, and SD8020T2 for the tail. The fins use the clean SD8020. The parasitic drag is itemised in `mace2_drag.py`: pod, booms, junctions, control-surface gaps, sensors, antennas and horns, each with a source and a range. The fixed 0.007 fitted to the MACE0 glides is gone.
- Profile drag interpolates the UIUC tables: a PCHIP curve through each Re table's points, linear in log(Re) between tables, and no extrapolation in Cl. Until 2026-12-07 a degree-4 polynomial was fitted to each table (Cd RMS error 0.0028, max 0.012 against SG6041T). The change moved the total cd by −5% to +6% depending on speed (higher at 12–15 m/s, lower at 16–23 m/s), raised the max solar speed by 0.3–0.4 m/s and moved the other figures by about 1%. AVL's lift slope (CLAF) is now a least-squares line through each lift table's points with Cl −0.3 to 0.5.
- The drag range combines each item's range and each surface condition's profile-drag range root-sum-square. Induced drag is taken as exact. The propulsion range (below) is combined with the drag range root-sum-square, power by power and figure by figure (`mission` in `mace2_design.py`).
- Propulsion is the preliminary-design model, as the props and motors are not chosen yet (`docs/plans/propulsion-model.md`). The prop is `MomentumPropeller`: momentum theory for the prop's diameter times a profile efficiency of 0.80 (range 0.68–0.84), fitted to APC's 12x6E, 16x10E and 21x13E tables. It puts the disk-loading penalty in the climb, so the climb efficiency is lower than the cruise efficiency and a bigger prop helps. Against the APC 16x10E (options 1 and 3) and 21x13E (option 2) tables it gives power within 3% from 11 to 30 m/s. The motor and ESC are a fixed 0.85 (range 0.80–0.88), a placeholder.
- Until 2026-12-07 the propulsive efficiency was a fixed 0.6 × 0.85 = 0.51. The change lowered level-flight power by 8–20% (most at high speed: −18% to −20% at 30 m/s), raised the climb power by 8–16% (option 1 470 → 542 W, option 2 632 → 683 W, option 3 589 → 681 W) and moved the climb speed up by 1 m/s for options 1 and 3. The max solar speed rose by about 1.6–1.8 m/s and the 20 m/s endurance by 1–8 min. The propulsion range widens every band, mostly on the high-power side.
- **These propulsion figures are probably optimistic.** APC's tables are computed, not measured. The MACE0 powered flights gave an overall efficiency of about 0.47 at sea level (rechecked with today's drag: 0.43–0.51 across its range); the same model for MACE0 (two 12×6 props) gives about 0.65, so measured power is 1.37× the model's, above even its high-power end. The gap is largest at low speed and light thrust. The gap is not explained yet (slipstream drag, motors and ESCs at part load, real props below APC's figures) and is not applied here.
- 4.0 V per cell, 2.5 W per solar cell, no sun during the climb.
- Solar-assisted endurance is the cruise energy divided by (power needed − solar power).
- Speeds where wing strips' cl is above the tripped SG6041 data are left out: 9 and 10 m/s for option 1 (cl/clmax 1.34, 1.08), and 9–11 m/s for options 2 (1.41, 1.14, 0.94) and 3 (1.53, 1.23, 1.02). The tripped polar's clmax is lower than the clean one's, so option 2 and 3 lose 11 m/s compared with the clean-polar sweeps. At the climb speed, cl/clmax is 0.75 (option 1, 12 m/s), 0.79 (option 2, 12 m/s) and 0.73 (option 3, 13 m/s): the minimum-power speed sits close to the edge of the data, so the climb speed would be chosen with more margin in practice.
- Some strips' Re is above the polar data at 22 m/s and above for options 1 and 3 (SG6041T up to 499k), and at 14 m/s and above for option 2 (its 0.36 m chord tailplane passes the top SD8020T2 table, 203k). There the highest-Re table is used, which slightly overestimates profile drag. The SD8020T2 data has only two Re tables (61k, 203k) and its trip is at 25% chord, so the tail drag is the least well supported part of the wing drag.

# Aircraft Performance Summary

From `assess_solar_performance` on the 6000 m airspeed sweeps in `mace2_option*.csv`. Each figure is the likely value, with the range from the low and high drag in brackets (`power_low` and `power_high` in the sweeps).

| **Group** | **Parameter** | **Condition** | **Option 1** | **Option 2** | **Option 3** |
|---|---|---|---:|---:|---:|
| **Aircraft** | Mass | — | 8.0 kg | 11.0 kg | 10.0 kg |
|  | Wingspan, $b$ | — | 4.58 m | 5.88 m | 4.97 m |
|  | Wing area, $S$ | — | 2.18 m² | 2.79 m² | 2.38 m² |
|  | Aspect ratio, AR | — | 9.63 | 12.39 | 10.39 |
|  | Battery | — | 6S 17.4 Ah: 6 × 6S 2900 mAh in parallel (6S6P), 2.2 kg | 10S 15 Ah: 6 × 5S 5000 mAh, 2 in series × 3 in parallel (10S3P), 3.38 kg | 6S 17.4 Ah (pack layout not specified) |
| **Solar** | Solar panels | — | 92 | 124 | 100 |
| **Airspeed** | Landing | 4000 m, CL 0.7 | 11.21 m/s | 11.61 m/s | 12.00 m/s |
|  | Max. solar | 6000 m | 17.30 m/s (16.66–18.17) | 18.03 m/s (17.37–18.96) | 17.16 m/s (16.55–18.01) |
| **Climb** | Climb speed (min. power) | 6000 m | 12 m/s | 12 m/s | 13 m/s |
|  | Climb power | 2000 m in 15 min, no sun | 467 W (458–474) | 628 W (616–638) | 586 W (574–595) |
| **Energy** | Capacity used | 2000 m in 15 min, no sun | 4.86 Ah (4.77–4.94) | 3.93 Ah (3.85–3.99) | 6.10 Ah (5.98–6.20) |
|  | Cruise capacity remaining | To 30% reserve | 7.32 Ah (7.24–7.41) | 6.57 Ah (6.51–6.65) | 6.08 Ah (5.98–6.20) |
| **Endurance Post Climb** | No-sun endurance | 6000 m, 20 m/s | 34 min (30–38) | 41 min (37–46) | 25 min (23–29) |
|  | No-sun endurance | 6000 m, 30 m/s | 12 min (11–14) | 15 min (13–17) | 9 min (8–11) |
|  | Solar-assisted endurance | 6000 m, 30 m/s | 16 min (14–20) | 20 min (18–24) | 13 min (11–16) |

## Assumptions and data limits

- Drag is an a-priori build-up with no flight calibration. The main wing and tailplane are covered in cells, so their profile drag uses tripped polars: SG6041T, and SD8020T2 for the tail. The fins use the clean SD8020. The parasitic drag is itemised in `mace2_drag.py`: pod, booms, junctions, control-surface gaps, sensors, antennas and horns, each with a source and a range. The fixed 0.007 fitted to the MACE0 glides is gone.
- The drag range combines each item's range and each surface condition's profile-drag range root-sum-square. Induced drag and propulsive efficiency are taken as exact, so the band does not include them.
- Propulsive efficiency is 0.6 (propeller) × 0.85 (motor) = 0.51 for every option, and the climb power includes it.
- 4.0 V per cell, 2.5 W per solar cell, no sun during the climb.
- Solar-assisted endurance is the cruise energy divided by (power needed − solar power).
- Speeds where wing strips' cl is above the tripped SG6041 data are left out: 9 and 10 m/s for option 1 (cl/clmax 1.34, 1.09), and 9–11 m/s for options 2 (1.42, 1.15, 0.95) and 3 (1.54, 1.24, 1.03). The tripped polar's clmax is lower than the clean one's, so option 2 and 3 lose 11 m/s compared with the clean-polar sweeps. At the climb speed, cl/clmax is 0.76 (option 1), 0.80 (option 2) and 0.74 (option 3).
- Some strips' Re is above the polar data at 22 m/s and above for options 1 and 3 (SG6041T up to 499k), and at 14 m/s and above for option 2 (its 0.36 m chord tailplane passes the top SD8020T2 table, 203k). There the highest-Re table is used, which slightly overestimates profile drag. The SD8020T2 data has only two Re tables (61k, 203k) and its trip is at 25% chord, so the tail drag is the least well supported part of the wing drag.

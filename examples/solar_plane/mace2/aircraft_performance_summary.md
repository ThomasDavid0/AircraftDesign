# Aircraft Performance Summary

From `assess_solar_performance` on the 6000 m airspeed sweeps in `mace2_option*.csv`.

| **Group** | **Parameter** | **Condition** | **Option 1** | **Option 2** | **Option 3** |
|---|---|---|---:|---:|---:|
| **Aircraft** | Mass | — | 8.0 kg | 11.0 kg | 10.0 kg |
|  | Wingspan, $b$ | — | 4.58 m | 5.88 m | 4.97 m |
|  | Wing area, $S$ | — | 2.18 m² | 2.79 m² | 2.38 m² |
|  | Aspect ratio, AR | — | 9.63 | 12.39 | 10.39 |
|  | Battery | — | 6S 17.4 Ah: 6 × 6S 2900 mAh in parallel (6S6P), 2.2 kg | 10S 15 Ah: 6 × 5S 5000 mAh, 2 in series × 3 in parallel (10S3P), 3.38 kg | 6S 17.4 Ah (pack layout not specified) |
| **Solar** | Solar panels | — | 92 | 124 | 100 |
| **Airspeed** | Landing | 4000 m, CL 0.7 | 11.21 m/s | 11.61 m/s | 12.00 m/s |
|  | Max. solar | 6000 m | 18.14 m/s | 19.11 m/s | 17.94 m/s |
| **Climb** | Climb speed (min. power) | 6000 m | 11 m/s | 12 m/s | 12 m/s |
|  | Climb power | 2000 m in 15 min, no sun | 458 W | 615 W | 574 W |
| **Energy** | Capacity used | 2000 m in 15 min, no sun | 4.77 Ah | 3.84 Ah | 5.98 Ah |
|  | Cruise capacity remaining | To 30% reserve | 7.41 Ah | 6.66 Ah | 6.20 Ah |
| **Endurance Post Climb** | No-sun endurance | 6000 m, 20 m/s | 38 min | 47 min | 29 min |
|  | No-sun endurance | 6000 m, 30 m/s | 13 min | 17 min | 11 min |
|  | Solar-assisted endurance | 6000 m, 30 m/s | 19 min | 25 min | 15 min |

## Assumptions and data limits

- Propulsive efficiency is 0.6 (propeller) × 0.85 (motor) = 0.51 for every option, and the climb power includes it.
- 4.0 V per cell, 2.5 W per solar cell, no sun during the climb.
- Solar-assisted endurance is the cruise energy divided by (power needed − solar power).
- 9 and 10 m/s are left out of every option: the wing strips' cl is above the SG6041 data (cl/clmax up to 1.26 for option 1, 1.32 for option 2, 1.43 for option 3). At the climb speed, cl/clmax is 0.82 (option 1), 0.72 (option 2) and 0.78 (option 3).
- Above 23 m/s (above 20 m/s for option 2, from the 0.36 m chord tailplane), some strips' Re is above the measured polars (SG6041 up to 500k, SD8020 up to 305k), so the highest-Re polar is used. That slightly overestimates profile drag, so the 30 m/s figures are slightly conservative.

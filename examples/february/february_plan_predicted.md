# February plan at the stand-in site (predicted MACE0 model)

MACE0, MACE0 2 x 4S 5 Ah, reserve 20%. Weather: analogue (best match, 87 members) for 2027-02-10 00:00 to 2027-02-11 12:00 UTC: past weather from the archive, fetched 2026-12-14 11:40 UTC; feasibility in the median of the members (air +19.7 K warmer than the ISA).

Weather data by Open-Meteo.com (CC BY 4.0).

## Base plan

launch 10:00 local; EAS climb 12.0, transit 13.0, pattern 12.0 m/s; pattern radius 150 m; top 6000 m after 50% of the time on station.

In the median weather, at the model's ends:

| end | feasible | duration min | battery Wh | solar Wh | SoC at end | margin Wh | point of no return min | problems |
| --- | --- | --- | --- | --- | --- | --- | --- | --- |
| low | yes | 160 | -1.7 | 418.5 | 100% | 124.1 | never |  |
| likely | yes | 160 | -2.4 | 380.4 | 100% | 124.1 | never |  |
| high | yes | 160 | -4.3 | 342.4 | 100% | 124.1 | never |  |

Monte Carlo (115 s), each part of the model drawn between its ends (triangular) and the weather drawn from the 87 members:

200 draws: lands above the reserve 100% (never below it in flight 100%), every leg feasible 95%, lands above the reserve with every leg feasible 95%.

Margin over the reserve (Wh) at landing: p5 124.1, p10 124.1, p25 124.1, p50 124.1, p75 124.1, p90 124.1, p95 124.1; at its lowest in flight: p5 72.6, p10 76.1, p25 81.7, p50 85.8, p75 88.9, p90 91.2, p95 93.1.

| leg | kind | item | flown | feasible | median s | median Wh | problems |
| --- | --- | --- | --- | --- | --- | --- | --- |
| 0 | Takeoff | 1 | 100% | 100% | 150 | 6.4 |  |
| 2 | Loiter | 3 | 100% | 97% | 852 | 31.3 | ground speed |
| 4 | Goto | 5 | 100% | 99% | 298 | -1.6 | ground speed |
| 6 | Loiter | 6 | 100% | 95% | 3610 | -51.6 | ground speed |
| 9 | Loiter | 8 | 100% | 95% | 3600 | -78.3 | ground speed |
| 12 | Goto | 10 | 100% | 99% | 264 | -5.0 | ground speed |
| 13 | Loiter | 11 | 100% | 99% | 604 | -27.1 | ground speed |
| 14 | Land | 12 | 100% | 100% | 208 | -7.8 |  |

The five draws with the lowest margin in flight:

| member | u_polar | u_propulsion | u_solar | cloud_factor | min_margin_wh | margin_wh | reason |
| --- | --- | --- | --- | --- | --- | --- | --- |
| 48 | 0.10 | 0.37 | 0.76 | 0.51 | 34.87 | 50.43 | mission complete |
| 44 | 0.51 | 0.78 | 0.38 | 0.68 | 49.68 | 79.55 | mission complete |
| 16 | 0.50 | 0.89 | 0.20 | 0.85 | 61.90 | 124.14 | mission complete |
| 47 | -0.01 | -0.02 | -0.42 | 0.56 | 67.63 | 124.14 | mission complete |
| 50 | -0.50 | 0.56 | -0.26 | 0.67 | 67.82 | 124.14 | mission complete |

Rank correlation of the lowest margin in flight with: u_propulsion -0.79, cloud_factor +0.42, wind_10m +0.31, u_polar -0.19, wind_400hPa +0.15, u_solar -0.15, sea_level_pressure +0.08, wind_550hPa +0.05, wind_600hPa -0.03, wind_500hPa +0.02, temperature_offset +0.02, wind_450hPa +0.00

## Optimisation

Pattern search over launch, eas_climb, eas_transit, eas_pattern, radius, top, climb_at, maximising the 10th percentile, over 29 of the 87 weather members (every third), of the lowest margin over the reserve in flight with every part of the model at its high battery-power end, less 50 Wh times the share of members with a leg not feasible: 64 plans, 1139 s. The score goes from 49.3 Wh (base) to 79.3 Wh.

## Optimised plan

launch 13:08 local; EAS climb 11.5, transit 11.5, pattern 12.0 m/s; pattern radius 150 m; top 6000 m after 50% of the time on station.

In the median weather, at the model's ends:

| end | feasible | duration min | battery Wh | solar Wh | SoC at end | margin Wh | point of no return min | problems |
| --- | --- | --- | --- | --- | --- | --- | --- | --- |
| low | yes | 162 | -0.3 | 491.2 | 100% | 124.1 | never |  |
| likely | yes | 162 | -1.0 | 446.6 | 100% | 124.1 | never |  |
| high | yes | 162 | -2.5 | 401.9 | 100% | 124.1 | never |  |

Monte Carlo (119 s), each part of the model drawn between its ends (triangular) and the weather drawn from the 87 members:

200 draws: lands above the reserve 100% (never below it in flight 100%), every leg feasible 97%, lands above the reserve with every leg feasible 97%.

Margin over the reserve (Wh) at landing: p5 124.1, p10 124.1, p25 124.1, p50 124.1, p75 124.1, p90 124.1, p95 124.1; at its lowest in flight: p5 89.6, p10 94.1, p25 100.0, p50 105.3, p75 109.6, p90 113.0, p95 114.4.

| leg | kind | item | flown | feasible | median s | median Wh | problems |
| --- | --- | --- | --- | --- | --- | --- | --- |
| 0 | Takeoff | 1 | 100% | 100% | 150 | 3.3 |  |
| 2 | Loiter | 3 | 100% | 97% | 852 | 15.4 | ground speed |
| 4 | Goto | 5 | 100% | 97% | 368 | -10.1 | ground speed |
| 6 | Loiter | 6 | 100% | 97% | 3612 | -91.0 | ground speed |
| 9 | Loiter | 8 | 100% | 97% | 3600 | -75.6 | ground speed |
| 12 | Goto | 10 | 100% | 98% | 313 | -6.2 | ground speed |
| 13 | Loiter | 11 | 100% | 100% | 604 | -23.0 |  |
| 14 | Land | 12 | 100% | 100% | 208 | -7.3 |  |

The five draws with the lowest margin in flight:

| member | u_polar | u_propulsion | u_solar | cloud_factor | min_margin_wh | margin_wh | reason |
| --- | --- | --- | --- | --- | --- | --- | --- |
| 44 | 0.51 | 0.78 | 0.38 | 0.35 | -5.16 | 3.10 | mission complete |
| 17 | 0.45 | 0.25 | 0.01 | 0.39 | 42.94 | 55.58 | mission complete |
| 44 | 0.29 | -0.08 | 0.12 | 0.35 | 51.95 | 60.48 | mission complete |
| 17 | 0.61 | 0.02 | -0.12 | 0.39 | 56.45 | 69.26 | mission complete |
| 44 | -0.50 | -0.15 | 0.25 | 0.35 | 65.10 | 73.53 | mission complete |

Rank correlation of the lowest margin in flight with: u_propulsion -0.62, cloud_factor +0.61, wind_10m +0.57, wind_550hPa +0.42, u_solar -0.25, wind_600hPa +0.20, wind_400hPa +0.19, temperature_offset +0.19, u_polar -0.15, wind_500hPa +0.14, wind_450hPa +0.09, sea_level_pressure -0.03

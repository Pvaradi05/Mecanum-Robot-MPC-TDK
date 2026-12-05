# Step A: choice of the estimator gain λ (OF-NMPC, the NMPC's final weights)

Reproducibility check: NMPC, seed 0, re-run of its tuning batch 0: J = 52.2320; recorded 52.2320; difference +0.0000 (+0.000 %).

λ* = **0.02** (lowest mean J over the seeds).

| controller | J seed 0 | J seed 1 | J seed 2 | J mean ± std | J track | J y30_psi90 | J y30_psi150 | lost runs |
|---|---|---|---|---|---|---|---|---|
| NMPC (reference) | 52.232 | 52.815 | 52.041 | 52.363 ± 0.403 | 0.973 | 209.938 | 702.884 | 0 |
| OF-NMPC λ = 0.02 | 53.213 | 54.033 | 53.320 | 53.522 ± 0.446 | 0.759 | 237.108 | 852.458 | 0 |
| OF-NMPC λ = 0.05 | 59.129 | 59.443 | 60.429 | 59.667 ± 0.678 | 0.718 | 273.895 | 1079.597 | 0 |
| OF-NMPC λ = 0.1 | 71.918 | 71.879 | 70.824 | 71.540 ± 0.621 | 0.723 | 334.203 | 1515.098 | 0 |
| OF-NMPC λ = 0.2 | 93.071 | 95.138 | 92.309 | 93.506 ± 1.463 | 0.767 | 460.163 | 2316.661 | 0 |

Bryson index components per start (mean over seeds; position, heading, velocity, yaw rate, torque):

| controller | start | position | heading | velocity | yaw rate | torque |
|---|---|---|---|---|---|---|
| NMPC | track | 0.3432 | 0.01177 | 0.3303 | 0.2152 | 0.07269 |
| NMPC | y30_psi90 | 62.88 | 123.1 | 7.333 | 6.538 | 10.11 |
| NMPC | y30_psi150 | 160.4 | 487 | 7.045 | 11.18 | 37.17 |
| λ = 0.02 | track | 0.1335 | 0.009113 | 0.3345 | 0.2082 | 0.07338 |
| λ = 0.02 | y30_psi90 | 67.96 | 138.3 | 8.871 | 8.138 | 13.83 |
| λ = 0.02 | y30_psi150 | 197.4 | 564.8 | 10.34 | 16.2 | 63.67 |
| λ = 0.05 | track | 0.07763 | 0.008273 | 0.3448 | 0.2137 | 0.07408 |
| λ = 0.05 | y30_psi90 | 74.31 | 155.5 | 11.14 | 10.15 | 22.8 |
| λ = 0.05 | y30_psi150 | 248.4 | 653.5 | 16.82 | 22.35 | 138.5 |
| λ = 0.1 | track | 0.05775 | 0.008431 | 0.3573 | 0.2236 | 0.07604 |
| λ = 0.1 | y30_psi90 | 80.81 | 176.1 | 14.76 | 13.47 | 49.01 |
| λ = 0.1 | y30_psi150 | 399.4 | 749.3 | 26.73 | 29.07 | 310.6 |
| λ = 0.2 | track | 0.04977 | 0.008144 | 0.3943 | 0.2345 | 0.08061 |
| λ = 0.2 | y30_psi90 | 89.45 | 205.2 | 19.51 | 18.79 | 127.2 |
| λ = 0.2 | y30_psi150 | 520 | 955.5 | 32.06 | 43.08 | 766 |

Tracking RMSE per path (track start, mean over seeds) and Δu RMS:

| controller | tune_smooth_001_tangent [mm / °] | tune_polygon_000_fixed [mm / °] | tune_tight_000_fixed [mm / °] | Δu RMS [mN m] |
|---|---|---|---|---|
| NMPC | 2.000 / 0.123 | 3.245 / 0.105 | 3.234 / 0.102 | 8.35 |
| λ = 0.02 | 1.021 / 0.093 | 2.537 / 0.106 | 1.594 / 0.102 | 8.41 |
| λ = 0.05 | 0.960 / 0.087 | 1.889 / 0.093 | 1.229 / 0.097 | 8.51 |
| λ = 0.1 | 0.958 / 0.088 | 1.495 / 0.095 | 1.097 / 0.098 | 8.70 |
| λ = 0.2 | 0.985 / 0.087 | 1.268 / 0.100 | 1.070 / 0.090 | 9.11 |

Settling time [s] per recovery start and path (TDK definition of tune_mpc_bo: 1 cm, 2°, 2 s; mean over seeds, '–' = not settled in every seed):

| controller | y30_psi90 tune_smooth_001_tangent | y30_psi90 tune_polygon_000_fixed | y30_psi90 tune_tight_000_fixed | y30_psi150 tune_smooth_001_tangent | y30_psi150 tune_polygon_000_fixed | y30_psi150 tune_tight_000_fixed |
|---|---|---|---|---|---|---|
| NMPC | 1.55 | 1.47 | 1.35 | 2.18 | 2.63 | 2.12 |
| λ = 0.02 | 7.22 | 7.85 | 7.15 | 10.10 | 10.33 | 10.23 |
| λ = 0.05 | 4.47 | 4.73 | 4.50 | 6.12 | 6.40 | 6.27 |
| λ = 0.1 | 3.73 | 3.55 | 2.97 | 6.78 | 7.13 | 5.82 |
| λ = 0.2 | 4.25 | 4.07 | 3.95 | 8.42 | 8.77 | 7.78 |

d̂ behaviour (OF-NMPC): fluctuation RMS on the track start (std over the run, mean over paths and seeds) and peak |d̂| on the recovery starts (max and mean over paths and seeds) – ξ [N], η [N], ψ [N m]:

| λ | d̂ fluctuation RMS, track | d̂ peak, recovery (max) | d̂ peak, recovery (mean) |
|---|---|---|---|
| 0.02 | 0.173, 0.319, 0.004 | 32.8, 19.4, 8.5 | 17.0, 12.5, 5.8 |
| 0.05 | 0.189, 0.379, 0.005 | 79.1, 51.5, 20.6 | 41.2, 32.0, 14.0 |
| 0.1 | 0.201, 0.403, 0.006 | 85.1, 114.9, 36.3 | 60.4, 66.9, 25.7 |
| 0.2 | 0.208, 0.422, 0.008 | 209.6, 167.0, 55.6 | 128.1, 98.2, 42.5 |

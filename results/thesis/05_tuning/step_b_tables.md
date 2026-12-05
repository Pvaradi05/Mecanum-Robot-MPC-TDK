# Step B: BO re-tune of the OF-NMPC (λ = 0.02) – tables

Batch 0 weight vectors identical to the NMPC run's batch 0: **True**.
Trial index 2 of batch 0 (the NMPC's final weights): J = 53.2128; Step A, λ = 0.02, seed 0: 53.2128 (difference +0.0000).

| batch-0 trial | J (Step B) | J (Step A re-run) |
|---|---|---|
| 0 | 63.8571 | 63.8571 |
| 1 | 53.7780 | 53.7780 |
| 2 | 53.2128 | 53.2128 |
| 3 | 53.5115 | 53.5115 |
| 4 | 53.9226 | 53.9226 |
| 5 | 60.7981 | 60.7981 |
| 6 | 58.8056 | 58.8056 |
| 7 | 54.0965 | 54.0965 |

Best OF-NMPC trial: batch 0, index 2 (trial 3 of 32), J = 53.2128. The NMPC's weights rank 1 of 32 in the OF-NMPC run. NMPC run's best: batch 0, index 2, J = 52.2320.

| | Q (X, Y, ψ, φ̇1, φ̇2, φ̇3) | R | log10 (u) |
|---|---|---|---|
| NMPC | 1.027e+04, 1.027e+04, 1490, 26.51, 26.51, 0.4087 | 400 | 4.012, 3.173, 1.423, -0.389 |
| OF-NMPC, NMPC weights | 1.027e+04, 1.027e+04, 1490, 26.51, 26.51, 0.4087 | 400 | 4.012, 3.173, 1.423, -0.389 |
| OF-NMPC, re-tuned | 1.027e+04, 1.027e+04, 1490, 26.51, 26.51, 0.4087 | 400 | 4.012, 3.173, 1.423, -0.389 |

| | J | J track | J y30_psi90 | J y30_psi150 | Δu RMS track [mN m] | Δu RMS all [mN m] | lost |
|---|---|---|---|---|---|---|---|
| NMPC | 52.232 | 0.963 | 209.252 | 706.862 | 8.32 | 10.23 | 0 |
| OF-NMPC, NMPC weights | 53.213 | 0.749 | 238.006 | 845.799 | 8.39 | 10.38 | 0 |
| OF-NMPC, re-tuned | 53.213 | 0.749 | 238.006 | 845.799 | 8.39 | 10.38 | 0 |

Bryson components per start (mean over the paths): position, heading, velocity, yaw rate, torque

| | start | position | heading | velocity | yaw rate | torque |
|---|---|---|---|---|---|---|
| NMPC | track | 0.3436 | 0.01237 | 0.3173 | 0.2176 | 0.07259 |
| NMPC | y30_psi90 | 62.44 | 122.8 | 7.355 | 6.661 | 10.03 |
| NMPC | y30_psi150 | 162.5 | 489.1 | 6.924 | 10.89 | 37.49 |
| OF-NMPC, NMPC weights | track | 0.1308 | 0.008005 | 0.3295 | 0.207 | 0.07324 |
| OF-NMPC, NMPC weights | y30_psi90 | 67.81 | 139.3 | 8.94 | 8.069 | 13.9 |
| OF-NMPC, NMPC weights | y30_psi150 | 195.9 | 560.4 | 10.31 | 16.15 | 63.06 |
| OF-NMPC, re-tuned | track | 0.1308 | 0.008005 | 0.3295 | 0.207 | 0.07324 |
| OF-NMPC, re-tuned | y30_psi90 | 67.81 | 139.3 | 8.94 | 8.069 | 13.9 |
| OF-NMPC, re-tuned | y30_psi150 | 195.9 | 560.4 | 10.31 | 16.15 | 63.06 |

Tracking error, track start: RMSE [mm] / max [mm] / heading RMSE [°]

| | tune_smooth_001_tangent | tune_polygon_000_fixed | tune_tight_000_fixed |
|---|---|---|---|
| NMPC | 1.894 / 3.37 / 0.125 | 3.242 / 5.66 / 0.101 | 3.302 / 5.54 / 0.105 |
| OF-NMPC, NMPC weights | 0.980 / 2.45 / 0.092 | 2.485 / 6.74 / 0.094 | 1.649 / 5.41 / 0.094 |
| OF-NMPC, re-tuned | 0.980 / 2.45 / 0.092 | 2.485 / 6.74 / 0.094 | 1.649 / 5.41 / 0.094 |

Settling time [s] (tune_mpc_bo definition: 1 cm, 2°, held 2 s; '–' = not settled)

| | y30_psi90 tune_smooth_001_tangent | y30_psi90 tune_polygon_000_fixed | y30_psi90 tune_tight_000_fixed | y30_psi150 tune_smooth_001_tangent | y30_psi150 tune_polygon_000_fixed | y30_psi150 tune_tight_000_fixed |
|---|---|---|---|---|---|---|
| NMPC | 1.55 | 1.45 | 1.35 | 2.20 | 2.70 | 2.15 |
| OF-NMPC, NMPC weights | 7.20 | 7.90 | 7.15 | 10.25 | 10.30 | 10.15 |
| OF-NMPC, re-tuned | 7.20 | 7.90 | 7.15 | 10.25 | 10.30 | 10.15 |

d̂ (ξ [N], η [N], ψ [N m]): fluctuation RMS on the track start (mean over paths); peak |d̂| on the recovery starts (max / mean over the 6 runs)

| | fluctuation RMS, track | peak max | peak mean |
|---|---|---|---|
| OF-NMPC, NMPC weights | 0.173, 0.319, 0.004 | 32.0, 18.6, 8.3 | 17.0, 12.5, 5.8 |
| OF-NMPC, re-tuned | 0.173, 0.319, 0.004 | 32.0, 18.6, 8.3 | 17.0, 12.5, 5.8 |

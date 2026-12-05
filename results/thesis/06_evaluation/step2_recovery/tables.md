# Step 2: recovery from an initial offset

Settling time: first instant from which the position error < 1 cm and the heading error < 5° hold for 2 s (metrics.settling_time via report_recovery.runs); mean over the settled paths, (settled / 6), lost runs never settle.

| start | LTV-MPC | NMPC | OF-NMPC | RL | LTV-MPC (NMPC weights) |
|---|---|---|---|---|---|
| 30 cm, 45° | 1.47 s (6/6) | 1.45 s (6/6) | 6.26 s (6/6) | 1.25 s (6/6) | 1.45 s (6/6) |
| 30 cm, 90° | 2.00 s (6/6) | 1.53 s (6/6) | 6.44 s (6/6) | 1.46 s (6/6) | 1.77 s (6/6) |
| 30 cm, 135° | 2.75 s (6/6) | 2.22 s (6/6) | 8.50 s (6/6) | 2.76 s (6/6) | 2.52 s (6/6) |
| 30 cm, 170° | 3.27 s (6/6) | 2.66 s (6/6) | 9.60 s (6/6) | 3.49 s (6/6) | 3.05 s (6/6) |
| 100 cm, 45° | 4.44 s (6/6) | 3.98 s (6/6) | 14.31 s (6/6) | 4.63 s (6/6) | 4.40 s (6/6) |
| 100 cm, 90° | 5.54 s (6/6) | 3.82 s (6/6) | 13.12 s (6/6) | 6.50 s (6/6) | 5.67 s (6/6) |
| 100 cm, 135° | 7.17 s (6/6) | 3.93 s (6/6) | 13.98 s (6/6) | 6.67 s (6/6) | 12.14 s (4/6) |
| 100 cm, 170° | 8.90 s (6/6) | 3.86 s (6/6) | 13.55 s (6/6) | 6.56 s (6/6) | – s (0/6) |

Position / heading settling [s] (each band alone, held 2 s; mean over the paths where it settles) and the largest move-away distance d_away [mm] (max over the paths), 30 cm:

| heading error | LTV-MPC | NMPC | OF-NMPC | RL | LTV-MPC (NMPC weights) |
|---|---|---|---|---|---|
| 45° | 1.47 / 1.17, 0 | 1.45 / 1.17, 0 | 6.26 / 3.18, 0 | 1.25 / 1.11, 0 | 1.45 / 1.18, 0 |
| 90° | 2.00 / 1.68, 3 | 1.53 / 1.33, 0 | 6.44 / 5.02, 0 | 1.22 / 1.42, 0 | 1.77 / 1.53, 1 |
| 135° | 2.75 / 2.39, 30 | 2.22 / 1.99, 13 | 8.50 / 7.55, 17 | 1.33 / 2.76, 0 | 2.52 / 2.28, 28 |
| 170° | 3.27 / 2.95, 59 | 2.66 / 2.47, 21 | 9.58 / 8.92, 43 | 1.56 / 3.49, 0 | 3.05 / 2.82, 53 |

Position / heading settling [s] (each band alone, held 2 s; mean over the paths where it settles) and the largest move-away distance d_away [mm] (max over the paths), 100 cm:

| heading error | LTV-MPC | NMPC | OF-NMPC | RL | LTV-MPC (NMPC weights) |
|---|---|---|---|---|---|
| 45° | 4.44 / 3.11, 0 | 3.98 / 3.57, 0 | 14.31 / 8.60, 0 | 4.63 / 4.10, 0 | 4.40 / 3.11, 0 |
| 90° | 5.54 / 3.47, 100 | 3.82 / 3.64, 0 | 13.12 / 9.81, 0 | 5.17 / 6.50, 0 | 5.67 / 3.49, 165 |
| 135° | 7.17 / 4.62, 421 | 3.93 / 3.74, 0 | 13.98 / 12.09, 0 | 5.82 / 6.67, 0 | 12.14 / 6.49, 998 |
| 170° | 8.90 / 5.55, 755 | 3.86 / 3.66, 0 | 13.55 / 11.70, 0 | 5.27 / 6.56, 0 | – / –, 1000 |

OF-NMPC d̂ per start (6 paths): peak |d̂| per axis (max over the paths / mean over the paths) and the time from which |d̂_ξ|, |d̂_η| stay below 2× their tracking level until the end of the reference motion (mean over the paths where this happens, count). Tracking level: RMS of d̂ on the OF-NMPC's 0.10 m/s accuracy run of the byte-identical reference, after 3 s (per path; mean over the six: 0.227, 0.457, 0.002 N, N, N m).

| start | peak |d̂_ξ| [N] max / mean | peak |d̂_η| [N] | peak |d̂_ψ| [N m] | t(|d̂_ξ| < 2× level) [s] | t(|d̂_η| < 2× level) [s] |
|---|---|---|---|---|---|
| 30 cm, 45° | 6.7 / 3.5 | 13.6 / 11.8 | 2.05 / 1.65 | 5.28 (6/6) | 7.66 (6/6) |
| 30 cm, 90° | 13.3 / 8.9 | 11.7 / 9.5 | 3.43 / 3.35 | 7.09 (6/6) | 7.44 (6/6) |
| 30 cm, 135° | 32.6 / 20.9 | 19.6 / 16.8 | 7.40 / 7.25 | 9.03 (6/6) | 9.52 (6/6) |
| 30 cm, 170° | 45.0 / 28.8 | 25.7 / 21.1 | 11.09 / 10.86 | 9.12 (6/6) | 11.85 (6/6) |
| 100 cm, 45° | 87.0 / 65.4 | 117.0 / 108.4 | 6.28 / 5.39 | 14.90 (5/6) | 16.02 (6/6) |
| 100 cm, 90° | 116.6 / 74.1 | 78.9 / 64.8 | 13.87 / 9.78 | 13.47 (5/6) | 14.69 (6/6) |
| 100 cm, 135° | 114.8 / 97.6 | 28.9 / 21.9 | 21.15 / 18.22 | 16.87 (5/6) | 14.57 (6/6) |
| 100 cm, 170° | 108.0 / 88.7 | 23.3 / 17.8 | 20.27 / 17.72 | 16.23 (5/6) | 14.12 (6/6) |

Motor-curve check: share of control steps (until the end of the reference motion, 6 paths pooled) with at least one wheel applying less torque than commanded (|τ_i| < |u_i| − 1 mN m), and the total limited time over the 6 paths [% / s]:

| start | LTV-MPC | NMPC | OF-NMPC | RL | LTV-MPC (NMPC weights) |
|---|---|---|---|---|---|
| 30 cm, 45° | 3.38 % / 8.00 s | 3.49 % / 8.25 s | 4.06 % / 9.60 s | 29.13 % / 68.90 s | 3.40 % / 8.05 s |
| 30 cm, 90° | 4.73 % / 11.20 s | 3.55 % / 8.40 s | 4.12 % / 9.75 s | 28.34 % / 67.05 s | 4.21 % / 9.95 s |
| 30 cm, 135° | 6.72 % / 15.90 s | 5.39 % / 12.75 s | 6.47 % / 15.30 s | 31.54 % / 74.60 s | 6.11 % / 14.45 s |
| 30 cm, 170° | 7.99 % / 18.90 s | 6.40 % / 15.15 s | 9.62 % / 22.75 s | 31.60 % / 74.75 s | 7.44 % / 17.60 s |
| 100 cm, 45° | 10.80 % / 25.55 s | 9.72 % / 23.00 s | 19.45 % / 46.00 s | 33.00 % / 78.05 s | 10.72 % / 25.35 s |
| 100 cm, 90° | 13.61 % / 32.20 s | 9.43 % / 22.30 s | 15.60 % / 36.90 s | 35.15 % / 83.15 s | 13.97 % / 33.05 s |
| 100 cm, 135° | 17.76 % / 42.00 s | 9.74 % / 23.05 s | 16.59 % / 39.25 s | 35.40 % / 83.75 s | 34.52 % / 57.25 s |
| 100 cm, 170° | 22.13 % / 52.35 s | 9.47 % / 22.40 s | 15.32 % / 36.25 s | 35.21 % / 83.30 s | 100.00 % / 19.95 s |

Figure (b): circle, 100 cm / 135° (the OF-NMPC stays within the 2 m limit).

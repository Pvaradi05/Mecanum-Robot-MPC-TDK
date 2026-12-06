# Step 7: horizon and sampling time (LTV-MPC, NMPC; final weights fixed, tuned at N = 10, T = 50 ms)

Accuracy 0.10 m/s (ten paths) and recovery 100 cm / 90° (six paths), --obs_noise, seed 0, one run at a time. N = 10, T = 50 ms accuracy = the Step 6 timing run. NMPC budget 0.8 T. compute_ms over both scenarios.

| controller | N | T [ms] | horizon [s] | position RMSE [mm] | lag RMSE [mm] | settling 100 cm / 90° [s] (settled) | compute_ms mean / p95 / max | steps > T (of) | budget hits | iteration-cap hits |
|---|---|---|---|---|---|---|---|---|---|---|
| LTV-MPC | 5 | 50 | 0.25 | 3.289 | 3.143 | 5.51 (6/6) | 2.11 / 3.06 / 5.8 | 0 (12111) |  |  |
| LTV-MPC | 10 | 50 | 0.50 | 3.303 | 3.170 | 5.54 (6/6) | 3.94 / 5.63 / 7.7 | 0 (12111) |  |  |
| LTV-MPC | 20 | 50 | 1.00 | 3.270 | 3.124 | 5.62 (6/6) | 12.32 / 14.30 / 63.6 | 1 (12111) |  |  |
| LTV-MPC | 30 | 50 | 1.50 | 3.263 | 3.121 | 5.55 (6/6) | 18.74 / 21.50 / 82.5 | 12 (12111) |  |  |
| LTV-MPC | 10 | 25 | 0.25 | 2.609 | 2.522 | 4.62 (6/6) | 4.41 / 4.79 / 8.7 | 0 (24215) |  |  |
| LTV-MPC | 10 | 100 | 1.00 | 5.017 | 4.781 | 7.82 (6/6) | 3.74 / 5.40 / 5.8 | 0 (6061) |  |  |
| NMPC | 5 | 50 | 0.25 | 3.062 | 2.914 | 3.80 (6/6) | 1.23 / 1.74 / 2.5 | 0 (12111) | 0 | 330 |
| NMPC | 10 | 50 | 0.50 | 3.076 | 2.944 | 3.82 (6/6) | 1.63 / 2.34 / 4.4 | 0 (12111) | 0 | 330 |
| NMPC | 20 | 50 | 1.00 | 3.040 | 2.900 | 3.79 (6/6) | 2.42 / 3.59 / 6.1 | 0 (12111) | 0 | 329 |
| NMPC | 30 | 50 | 1.50 | 3.038 | 2.898 | 3.83 (6/6) | 3.23 / 4.76 / 8.1 | 0 (12111) | 0 | 336 |
| NMPC | 10 | 25 | 0.25 | 2.382 | 2.294 | 3.66 (6/6) | 2.06 / 2.91 / 5.5 | 0 (24215) | 0 | 637 |
| NMPC | 10 | 100 | 1.00 | 4.829 | 4.589 | 4.20 (6/6) | 1.52 / 2.15 / 3.2 | 0 (6061) | 0 | 187 |

Identical-output check of --mpc_N: N = 10 recovery runs with --mpc_N 10 vs the TDK lanes (final_recovery/<ctl>_y100_psi090), max |diff| over every column except compute_ms, qp_ms: LTV-MPC 0, NMPC 0.

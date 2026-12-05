# Step 5: effect of the offset-free extension (NMPC vs OF-NMPC logs of Steps 2–4, no new runs)

## 1. Lag removal

Lag RMSE [mm] (mean signed lag [mm], + = behind) per path type and speed:

| path type | NMPC 0.05 | OF-NMPC 0.05 | NMPC 0.10 | OF-NMPC 0.10 | NMPC 0.12 | OF-NMPC 0.12 |
|---|---|---|---|---|---|---|
| smooth | 1.44 (+1.24) | 0.67 (+0.04) | 2.92 (+2.73) | 0.90 (+0.43) | 3.39 (+3.18) | 1.08 (+0.62) |
| sharp corners | 1.48 (+1.24) | 0.75 (+0.12) | 2.90 (+2.68) | 1.19 (+0.72) | 3.39 (+3.14) | 1.39 (+0.97) |
| tight | 1.50 (+1.31) | 0.90 (+0.50) | 3.02 (+2.86) | 2.44 (+2.16) | 3.54 (+3.35) | 3.01 (+2.72) |

Lag RMSE [mm] (mean signed lag) against the mass scale, mean over the 10 paths, 0.10 m/s:

| controller | 0.6 | 0.8 | 1 | 1.2 | 1.4 |
|---|---|---|---|---|---|
| NMPC | 2.12 (+1.89) | 2.52 (+2.32) | 2.94 (+2.75) | 3.37 (+3.19) | 3.78 (+3.61) |
| OF-NMPC | 1.16 (+0.73) | 1.30 (+0.89) | 1.45 (+1.04) | 1.60 (+1.18) | 1.76 (+1.33) |

## 2. d̂ against the identified resistance law

Law: the body-frame fit (results/thesis/02_rolling_resistance/fit_coefficients.json, model_rr.body_law_from_fit) evaluated at the measured body velocity with mg × the run's mass scale, as the force it exerts ON the robot (−w_rr; d̂ is a force on the robot, so d̂ ≈ −w_rr if the resistance is the only model error). Steady samples (evalcore.steady_mask). k = least-squares ratio d̂/law through the origin, pooled over the group (± std of the per-path k), R² of d̂ ≈ k·law. k_f, R²_f: the same against the law passed through the estimator's own update (law_filtered: f_k = f_k−1 + λ(law − f_k−1), f_0 = 0, time constant T/λ = 2.5 s). Units N, N, N m.

| group | paths | d̂_ξ mean / law_ξ mean | k_ξ (± std) | R²_ξ | k_f,ξ / R²_f,ξ | d̂_η mean / law_η mean | k_η (± std) | R²_η | k_f,η / R²_f,η | d̂_ψ mean / law_ψ mean | law_ψ RMS |
|---|---|---|---|---|---|---|---|---|---|---|---|
| smooth @ 0.05 m/s | 4 | -0.022 / -0.017 | 0.90 (± 0.08) | 0.88 | 1.01 / 0.98 | -0.009 / -0.003 | 0.83 (± 0.16) | 0.88 | 0.94 / 0.99 | 0.0011 / -0.0001 | 0.0291 |
| sharp corners @ 0.05 m/s | 3 | -0.006 / -0.006 | 0.83 (± 0.06) | 0.84 | 1.02 / 0.99 | -0.012 / -0.014 | 0.83 (± 0.21) | 0.85 | 1.00 / 0.99 | 0.0004 / -0.0005 | 0.0288 |
| tight @ 0.05 m/s | 3 | -0.038 / -0.043 | 0.66 (± 0.09) | 0.67 | 0.92 / 0.97 | -0.006 / 0.007 | 0.54 (± 0.13) | 0.57 | 0.93 / 0.99 | -0.0004 / -0.0002 | 0.0294 |
| smooth @ 0.10 m/s | 4 | -0.018 / -0.025 | 0.80 (± 0.08) | 0.86 | 0.96 / 1.00 | -0.015 / -0.006 | 0.82 (± 0.16) | 0.85 | 0.97 / 1.00 | 0.0002 / 0.0001 | 0.0292 |
| sharp corners @ 0.10 m/s | 3 | -0.000 / 0.008 | 0.75 (± 0.10) | 0.85 | 0.98 / 1.00 | -0.025 / -0.029 | 0.81 (± 0.17) | 0.87 | 1.00 / 1.00 | 0.0018 / -0.0001 | 0.0289 |
| tight @ 0.10 m/s | 3 | -0.085 / -0.095 | 0.41 (± 0.34) | 0.31 | 0.92 / 0.99 | -0.021 / 0.003 | 0.22 (± 0.09) | 0.20 | 0.96 / 1.00 | -0.0003 / 0.0007 | 0.0291 |
| smooth @ 0.12 m/s | 4 | -0.014 / -0.023 | 0.77 (± 0.10) | 0.83 | 0.96 / 1.00 | -0.025 / -0.005 | 0.79 (± 0.18) | 0.81 | 0.97 / 1.00 | -0.0003 / -0.0003 | 0.0290 |
| sharp corners @ 0.12 m/s | 3 | 0.007 / 0.018 | 0.72 (± 0.11) | 0.82 | 0.98 / 1.00 | -0.029 / -0.032 | 0.78 (± 0.18) | 0.86 | 1.00 / 1.00 | 0.0014 / 0.0008 | 0.0283 |
| tight @ 0.12 m/s | 3 | -0.102 / -0.113 | 0.37 (± 0.35) | 0.25 | 0.92 / 0.99 | -0.030 / -0.003 | 0.15 (± 0.06) | 0.13 | 0.96 / 1.00 | -0.0015 / -0.0003 | 0.0276 |
| mass 0.6 @ 0.10 m/s | 10 | -0.012 / -0.016 | 0.71 (± 0.27) | 0.73 | 0.98 / 0.99 | -0.013 / -0.007 | 0.88 (± 0.36) | 0.72 | 1.23 / 1.00 | 0.0002 / -0.0000 | 0.0218 |
| mass 0.8 @ 0.10 m/s | 10 | -0.019 / -0.021 | 0.72 (± 0.26) | 0.77 | 0.96 / 1.00 | -0.015 / -0.009 | 0.79 (± 0.31) | 0.74 | 1.08 / 1.00 | 0.0003 / -0.0000 | 0.0247 |
| mass 1 @ 0.10 m/s | 10 | -0.024 / -0.027 | 0.73 (± 0.25) | 0.79 | 0.96 / 1.00 | -0.019 / -0.011 | 0.72 (± 0.28) | 0.75 | 0.98 / 1.00 | 0.0006 / 0.0002 | 0.0291 |
| mass 1.2 @ 0.10 m/s | 10 | -0.028 / -0.032 | 0.74 (± 0.24) | 0.81 | 0.96 / 1.00 | -0.021 / -0.013 | 0.68 (± 0.26) | 0.76 | 0.91 / 1.00 | 0.0005 / 0.0002 | 0.0339 |
| mass 1.4 @ 0.10 m/s | 10 | -0.032 / -0.037 | 0.74 (± 0.23) | 0.82 | 0.96 / 0.99 | -0.024 / -0.015 | 0.64 (± 0.24) | 0.77 | 0.86 / 1.00 | 0.0001 / 0.0001 | 0.0399 |
| friction 0.3 @ 0.10 m/s | 10 | -0.020 / -0.027 | 0.73 (± 0.25) | 0.80 | 0.96 / 1.00 | -0.018 / -0.011 | 0.70 (± 0.27) | 0.75 | 0.95 / 1.00 | -0.0002 / -0.0002 | 0.0294 |
| friction 0.5 @ 0.10 m/s | 10 | -0.023 / -0.027 | 0.73 (± 0.25) | 0.79 | 0.96 / 1.00 | -0.018 / -0.011 | 0.71 (± 0.28) | 0.75 | 0.96 / 1.00 | 0.0000 / 0.0003 | 0.0291 |
| friction 0.7 @ 0.10 m/s | 10 | -0.023 / -0.027 | 0.73 (± 0.25) | 0.79 | 0.96 / 1.00 | -0.018 / -0.011 | 0.72 (± 0.28) | 0.75 | 0.97 / 1.00 | 0.0003 / 0.0002 | 0.0289 |
| friction 0.9 @ 0.10 m/s | 10 | -0.024 / -0.027 | 0.73 (± 0.25) | 0.79 | 0.96 / 1.00 | -0.019 / -0.011 | 0.72 (± 0.28) | 0.75 | 0.98 / 1.00 | 0.0006 / 0.0002 | 0.0291 |
| friction 1.1 @ 0.10 m/s | 10 | -0.023 / -0.027 | 0.73 (± 0.25) | 0.79 | 0.96 / 1.00 | -0.018 / -0.011 | 0.73 (± 0.28) | 0.75 | 0.98 / 1.00 | 0.0001 / 0.0001 | 0.0293 |

## 3. Convergence of d̂_ξ to the law (accuracy 0.10 m/s, OF-NMPC)

Estimator: T/λ = 2.50 s; nominal time for the error to fall to 20 % from d̂_0 = 0: T·ln 0.2 / ln(1 − λ) = 3.98 s. Converged at = the first time from which |d̂_ξ − law_ξ| < tolerance holds until the end (constant-speed samples outside the corner windows). Last column: the same test for the law passed through the estimator's own update (law_filtered, no simulation), i.e. when the estimator's first-order dynamics alone would let d̂ enter the band on this path.

| path | tolerance 20 % of RMS law_ξ [N] | d̂_ξ converged at [s] | first steady sample [s] | law_filtered converged at [s] |
|---|---|---|---|---|
| corners_sharp_square | 0.0553 | – | 0.00 | – |
| corners_smooth | 0.0780 | 23.80 | 0.00 | 23.75 |
| corners_straight_turn | 0.0779 | 14.95 | 0.00 | – |
| dynamic_circle_small | 0.0619 | – | 0.00 | – |
| dynamic_rose | 0.0626 | – | 0.00 | – |
| dynamic_slalom | 0.0612 | 17.50 | 0.00 | 17.50 |
| shapes_circle | 0.0596 | 47.15 | 2.00 | 47.15 |
| shapes_figure8 | 0.0598 | 61.00 | 2.00 | 61.00 |
| shapes_rounded_square | 0.0593 | 56.20 | 2.00 | 56.20 |
| shapes_sharp_square | 0.0591 | 59.90 | 2.00 | 59.90 |
| **mean (converged paths)** | | 40.07 (7/10) | | 44.25 (6/10) |

## 4. Noise in d̂ (steady samples; mean over the group's paths)

std over the run (handoff 3's measure, 0.17 / 0.32 N / 0.004 N m on the tuning paths) and RMS around a centred 2 s moving mean [N, N, N m]:

| group | std ξ / η / ψ | RMS around 2 s mean ξ / η / ψ |
|---|---|---|
| smooth @ 0.05 m/s | 0.102 / 0.226 / 0.0025 | 0.007 / 0.007 / 0.0009 |
| sharp corners @ 0.05 m/s | 0.126 / 0.207 / 0.0016 | 0.007 / 0.007 / 0.0006 |
| tight @ 0.05 m/s | 0.078 / 0.206 / 0.0028 | 0.007 / 0.009 / 0.0012 |
| smooth @ 0.10 m/s | 0.195 / 0.493 / 0.0023 | 0.006 / 0.008 / 0.0006 |
| sharp corners @ 0.10 m/s | 0.223 / 0.426 / 0.0012 | 0.011 / 0.015 / 0.0003 |
| tight @ 0.10 m/s | 0.103 / 0.289 / 0.0020 | 0.014 / 0.034 / 0.0007 |
| smooth @ 0.12 m/s | 0.222 / 0.570 / 0.0018 | 0.007 / 0.010 / 0.0006 |
| sharp corners @ 0.12 m/s | 0.240 / 0.483 / 0.0017 | 0.013 / 0.017 / 0.0003 |
| tight @ 0.12 m/s | 0.107 / 0.295 / 0.0013 | 0.018 / 0.046 / 0.0006 |
| mass 0.6 @ 0.10 m/s | 0.106 / 0.309 / 0.0012 | 0.008 / 0.014 / 0.0004 |
| mass 0.8 @ 0.10 m/s | 0.141 / 0.361 / 0.0013 | 0.008 / 0.016 / 0.0004 |
| mass 1 @ 0.10 m/s | 0.176 / 0.412 / 0.0019 | 0.010 / 0.018 / 0.0005 |
| mass 1.2 @ 0.10 m/s | 0.211 / 0.461 / 0.0020 | 0.012 / 0.020 / 0.0006 |
| mass 1.4 @ 0.10 m/s | 0.248 / 0.506 / 0.0026 | 0.014 / 0.023 / 0.0008 |
| friction 0.3 @ 0.10 m/s | 0.176 / 0.400 / 0.0015 | 0.010 / 0.018 / 0.0005 |
| friction 0.5 @ 0.10 m/s | 0.176 / 0.405 / 0.0018 | 0.010 / 0.018 / 0.0005 |
| friction 0.7 @ 0.10 m/s | 0.175 / 0.409 / 0.0018 | 0.010 / 0.018 / 0.0005 |
| friction 0.9 @ 0.10 m/s | 0.176 / 0.412 / 0.0019 | 0.010 / 0.018 / 0.0005 |
| friction 1.1 @ 0.10 m/s | 0.175 / 0.413 / 0.0018 | 0.010 / 0.018 / 0.0005 |

## 5. Windup and its cause (recovery runs)

Share of the peak |d̂_ξ| accumulated in steps with at least one curve-limited wheel (increments d̂_k − d̂_k−1 attributed to row k−1's u/τ; signed toward the peak), and the share of steps up to the peak that were curve-limited; mean over the 6 paths (min – max):

| start | t(peak) [s] | peak d̂_ξ [N] | share of the peak while limited | limited steps until the peak |
|---|---|---|---|---|
| 30 cm, 45° | 0.88 | +3.5 | 1.000 (1.000 – 1.000) | 1.000 |
| 30 cm, 90° | 1.00 | +8.9 | 1.000 (1.000 – 1.000) | 1.000 |
| 30 cm, 135° | 1.41 | +20.9 | 1.000 (1.000 – 1.000) | 1.000 |
| 30 cm, 170° | 1.66 | +28.8 | 1.000 (1.000 – 1.000) | 1.000 |
| 100 cm, 45° | 3.78 | +65.4 | 1.000 (1.000 – 1.000) | 1.000 |
| 100 cm, 90° | 2.23 | +74.1 | 1.000 (1.000 – 1.000) | 1.000 |
| 100 cm, 135° | 3.30 | +97.6 | 1.000 (1.000 – 1.000) | 1.000 |
| 100 cm, 170° | 2.99 | +88.7 | 1.000 (1.000 – 1.000) | 1.000 |

Slip indicator: mean over the steps of the RMS over the wheels of (measured wheel speed − W ν_measured) [rad/s]; transient = until the settling time (whole run if not settled), tracking = after it; mean over the 6 paths × 4 heading errors per distance. Reference: the accuracy runs at 0.10 m/s (pure tracking).

| controller | distance | until the d̂ peak | transient | tracking | curve-limited steps | other steps | accuracy 0.10 m/s |
|---|---|---|---|---|---|---|---|
| LTV-MPC | 30 cm | – | 1.522 | 0.220 | 1.588 | 0.221 | 0.225 |
| LTV-MPC | 100 cm | – | 3.899 | 0.221 | 3.999 | 0.223 | 0.225 |
| NMPC | 30 cm | – | 2.107 | 0.227 | 2.206 | 0.229 | 0.234 |
| NMPC | 100 cm | – | 3.180 | 0.226 | 3.267 | 0.228 | 0.234 |
| OF-NMPC | 30 cm | 2.869 | 0.814 | 0.227 | 2.112 | 0.234 | 0.234 |
| OF-NMPC | 100 cm | 5.122 | 1.636 | 0.226 | 3.158 | 0.236 | 0.234 |
| RL | 30 cm | – | 1.285 | 0.571 | 0.814 | 0.523 | 0.601 |
| RL | 100 cm | – | 1.200 | 0.550 | 0.947 | 0.501 | 0.601 |
| LTV-MPC (NMPC weights) | 30 cm | – | 1.762 | 0.226 | 1.829 | 0.228 | 0.233 |
| LTV-MPC (NMPC weights) | 100 cm | – | 3.993 | 0.226 | 4.053 | 0.229 | 0.233 |

Wheel speed in the curve-limited wheel-steps (recovery, metrics.window rows, 4 heading errors × 6 paths pooled per distance). τ is the applied torque at the last physics substep of the control step, so the speed it belongs to is the next row's w. Actuator model (own_mecanum.py): full 1.95 N m below 2.8 rad/s, 3.0 (1 − |w| / 8.06) N m above, zero from the no-load speed 8.06 rad/s on, for torque toward the motion (braking torque only ≤ 1.95 N m). Shares of the limited wheel-steps with the measured end-of-step speed |w| ≥ 8.06 rad/s, with 2.8 ≤ |w| < 8.06 rad/s, and with the speed implied by the measured body velocity |Wν| ≥ 8.06 rad/s; maximum |w| and |Wν| over the rows:

| controller | distance | limited wheel-steps | |w| ≥ 8.06 | 2.8 ≤ |w| < 8.06 | |Wν| ≥ 8.06 | max |w| [rad/s] | max |Wν| [rad/s] |
|---|---|---|---|---|---|---|---|
| LTV-MPC | 30 cm | 2694 | 0.883 | 0.115 | 0.902 | 40.4 | 28.5 |
| LTV-MPC | 100 cm | 8754 | 0.912 | 0.082 | 0.873 | 59.7 | 33.1 |
| NMPC | 30 cm | 2345 | 0.885 | 0.113 | 0.894 | 50.2 | 27.3 |
| NMPC | 100 cm | 5376 | 0.908 | 0.091 | 0.892 | 85.9 | 37.7 |
| OF-NMPC | 30 cm | 3086 | 0.880 | 0.118 | 0.891 | 50.2 | 31.3 |
| OF-NMPC | 100 cm | 8341 | 0.898 | 0.100 | 0.885 | 85.9 | 37.1 |
| RL | 30 cm | 8485 | 0.821 | 0.179 | 0.839 | 25.6 | 25.8 |
| RL | 100 cm | 11730 | 0.822 | 0.177 | 0.824 | 28.2 | 27.6 |
| LTV-MPC (NMPC weights) | 30 cm | 2625 | 0.864 | 0.133 | 0.878 | 45.7 | 30.9 |
| LTV-MPC (NMPC weights) | 100 cm | 8551 | 0.927 | 0.070 | 0.890 | 69.4 | 32.7 |
| OF-NMPC (until the d̂_ξ peak) | 30 cm | 1966 | 0.886 | 0.111 | 0.885 | 50.2 | 31.3 |
| OF-NMPC (until the d̂_ξ peak) | 100 cm | 4964 | 0.924 | 0.073 | 0.878 | 85.9 | 37.1 |

# Step 4: robustness to mass and roller friction

On the reference, --obs_noise, 0.10 m/s, the 10 test paths; one parameter at a time, the other nominal (mass scale 1.0, friction 0.9; nominal column = the accuracy run). The MPC models stay nominal. Cells: position RMSE / lag RMSE [mm] (report_accuracy samples, RMSE per path, mean over the 10 paths).

## mass scale [-]

| controller | 0.6 | 0.8 | 1 (nominal) | 1.2 | 1.4 |
|---|---|---|---|---|---|
| LTV-MPC | 2.44 / 2.26 | 2.86 / 2.71 | 3.30 / 3.17 | 3.75 / 3.62 | 4.20 / 4.07 |
| NMPC | 2.30 / 2.12 | 2.67 / 2.52 | 3.08 / 2.94 | 3.49 / 3.37 | 3.90 / 3.78 |
| OF-NMPC | 1.52 / 1.16 | 1.69 / 1.30 | 1.89 / 1.45 | 2.09 / 1.60 | 2.30 / 1.76 |
| RL | 1.14 / 0.94 | 1.04 / 0.83 | 0.97 / 0.74 | 0.94 / 0.69 | 0.96 / 0.71 |
| LTV-MPC (NMPC weights) | 2.30 / 2.12 | 2.67 / 2.52 | 3.08 / 2.94 | 3.49 / 3.36 | 3.91 / 3.79 |

## roller friction coefficient [-]

| controller | 0.3 | 0.5 | 0.7 | 0.9 (nominal) | 1.1 |
|---|---|---|---|---|---|
| LTV-MPC | 3.25 / 3.12 | 3.27 / 3.14 | 3.29 / 3.16 | 3.30 / 3.17 | 3.31 / 3.18 |
| NMPC | 3.03 / 2.90 | 3.05 / 2.92 | 3.07 / 2.94 | 3.08 / 2.94 | 3.09 / 2.95 |
| OF-NMPC | 1.84 / 1.42 | 1.87 / 1.44 | 1.88 / 1.44 | 1.89 / 1.45 | 1.89 / 1.46 |
| RL | 0.99 / 0.73 | 0.96 / 0.73 | 0.96 / 0.73 | 0.97 / 0.74 | 0.97 / 0.74 |
| LTV-MPC (NMPC weights) | 3.03 / 2.89 | 3.05 / 2.92 | 3.07 / 2.94 | 3.08 / 2.94 | 3.09 / 2.95 |

Slope of the RMSE against the mass scale (least squares over 0.6 … 1.4) [mm per unit mass scale]:

| controller | position | lag |
|---|---|---|
| LTV-MPC | 2.204 | 2.266 |
| NMPC | 2.020 | 2.086 |
| OF-NMPC | 0.980 | 0.754 |
| RL | -0.228 | -0.301 |
| LTV-MPC (NMPC weights) | 2.024 | 2.092 |

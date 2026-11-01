# Robusztusság modellhibára

A pályán indulva, megfigyelési zajjal, 0.1 m/s, a 10 tesztpálya; egyszerre egy paraméter változik, a másik névleges (tömegskála 1.0, súrlódás 0.9). Cellák: pozícióhiba RMSE (a pályák átlaga) / max (a legnagyobb) [mm], a referencia mozgásának végéig, a sarkok utáni 1 s nélkül. Az MPC-k modellje névleges marad.

## testtömeg-skála

| testtömeg-skála | LTV-MPC | NMPC | RL | LTV-MPC (NMPC weights) |
|---|---|---|---|---|
| 0.6 | 2.44 / 5.11 | 2.30 / 4.90 | 1.14 / 5.54 | 2.30 / 4.97 |
| 0.8 | 2.86 / 5.59 | 2.67 / 5.33 | 1.04 / 5.13 | 2.67 / 5.35 |
| 1 | 3.30 / 6.04 | 3.08 / 5.70 | 0.97 / 4.74 | 3.08 / 5.79 |
| 1.2 | 3.75 / 6.61 | 3.49 / 6.19 | 0.94 / 4.58 | 3.49 / 6.28 |
| 1.4 | 4.20 / 7.15 | 3.90 / 6.93 | 0.96 / 3.73 | 3.91 / 6.72 |

## súrlódási tényező

| súrlódási tényező | LTV-MPC | NMPC | RL | LTV-MPC (NMPC weights) |
|---|---|---|---|---|
| 0.3 | 3.25 / 6.14 | 3.03 / 5.92 | 0.99 / 4.58 | 3.03 / 5.78 |
| 0.5 | 3.27 / 6.03 | 3.05 / 5.75 | 0.96 / 4.72 | 3.05 / 5.72 |
| 0.7 | 3.29 / 6.18 | 3.07 / 5.78 | 0.96 / 4.43 | 3.07 / 5.69 |
| 0.9 | 3.30 / 6.04 | 3.08 / 5.70 | 0.97 / 4.74 | 3.08 / 5.79 |
| 1.1 | 3.31 / 6.22 | 3.09 / 5.73 | 0.97 / 4.90 | 3.09 / 5.82 |


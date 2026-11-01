# Nagy irányhibás indulás: 30 cm oldalirányban + irányhiba

`logs/runs/tune_mpc_bo_turn.sh`, a test_shapes, test_dynamic_slow, test_corners_slow pályái (0.1 m/s). Beállás: a pozícióhiba 1 cm, az irányhiba 2° alatt legalább 2 s-ig (metrics.settling_time); átlag / max a beállt futásokon. 'Utána RMS': a pozícióhiba RMS-e a beállástól a mozgás végéig. Számítás max: a legnagyobb lépésidő (párhuzamos futások mellett, csak tájékoztató); fallback: a megoldás nélküli lépések aránya; nem konvergált: az NMPC iteráció- vagy időkorlátnál megállt lépései (az utolsó iterált megy ki). A nagy szögekre hangolt LTV-MPC sora kimaradt: a BO-ja az S-t (nyomatékváltozás-büntetés) is hangolta, s = 1.06-tal futott.

| irányhiba | irányító | beállás átlag / max [s] | nem állt be | utána RMS [mm] | elveszett | számítás max [ms] | fallback [% lépés] | nem konvergált [% lépés] |
|---|---|---|---|---|---|---|---|---|
| 0° | LTV-MPC, Bryson | 1.70 / 2.40 | 0 / 10 | 4.11 | 0 | 247.1 | 0.00 | – |
| 0° | NMPC, Bryson | 1.69 / 2.35 | 0 / 10 | 4.11 | 0 | 6.4 | 0.00 | 4.07 |
| 0° | LTV-MPC, BO (követésre) | 1.09 / 1.55 | 0 / 10 | 0.54 | 0 | 57.4 | 0.00 | – |
| 0° | RL (±180°-on tanítva) | 3.02 / 8.85 | 0 / 10 | 0.67 | 0 | – | – | – |
| 30° | LTV-MPC, Bryson | 1.81 / 2.60 | 0 / 10 | 4.00 | 0 | 108.9 | 0.00 | – |
| 30° | NMPC, Bryson | 1.72 / 2.45 | 0 / 10 | 4.04 | 0 | 5.7 | 0.00 | 4.86 |
| 30° | LTV-MPC, BO (követésre) | 1.27 / 1.40 | 0 / 10 | 0.49 | 0 | 38.0 | 0.00 | – |
| 30° | RL (±180°-on tanítva) | 2.59 / 6.95 | 0 / 10 | 0.64 | 0 | – | – | – |
| 70° | LTV-MPC, Bryson | 2.35 / 2.70 | 0 / 10 | 4.03 | 0 | 43.8 | 0.00 | – |
| 70° | NMPC, Bryson | 1.84 / 2.05 | 0 / 10 | 4.06 | 0 | 6.1 | 0.00 | 4.61 |
| 70° | LTV-MPC, BO (követésre) | 1.27 / 1.45 | 0 / 10 | 0.46 | 0 | 63.1 | 0.00 | – |
| 70° | RL (±180°-on tanítva) | 2.18 / 7.10 | 0 / 10 | 0.64 | 0 | – | – | – |
| 90° | LTV-MPC, Bryson | 2.97 / 3.60 | 0 / 10 | 4.06 | 0 | 27.6 | 0.00 | – |
| 90° | NMPC, Bryson | 2.37 / 3.20 | 0 / 10 | 4.14 | 0 | 25.9 | 0.00 | 6.00 |
| 90° | LTV-MPC, BO (követésre) | 1.42 / 1.75 | 0 / 10 | 0.47 | 0 | 34.8 | 0.00 | – |
| 90° | RL (±180°-on tanítva) | 3.44 / 12.00 | 0 / 10 | 0.60 | 0 | – | – | – |
| 120° | LTV-MPC, Bryson | 5.51 / 9.60 | 0 / 10 | 4.02 | 0 | 37.2 | 0.00 | – |
| 120° | NMPC, Bryson | 2.64 / 3.25 | 0 / 10 | 4.06 | 0 | 35.8 | 0.00 | 7.45 |
| 120° | LTV-MPC, BO (követésre) | 1.68 / 2.15 | 0 / 10 | 0.46 | 0 | 52.3 | 0.00 | – |
| 120° | RL (±180°-on tanítva) | 4.53 / 11.30 | 0 / 10 | 0.62 | 0 | – | – | – |
| 150° | LTV-MPC, Bryson | 6.25 / 6.25 | 9 / 10 | 4.04 | 9 | 14.8 | 0.00 | – |
| 150° | NMPC, Bryson | 2.80 / 3.25 | 0 / 10 | 4.07 | 0 | 24.9 | 0.00 | 7.88 |
| 150° | LTV-MPC, BO (követésre) | 2.16 / 3.00 | 0 / 10 | 0.47 | 0 | 24.3 | 0.00 | – |
| 150° | RL (±180°-on tanítva) | 4.87 / 13.45 | 0 / 10 | 0.63 | 0 | – | – | – |
| 175° | LTV-MPC, Bryson | 7.80 / 7.80 | 9 / 10 | 3.85 | 9 | 26.7 | 0.00 | – |
| 175° | NMPC, Bryson | 3.15 / 3.45 | 0 / 10 | 4.12 | 0 | 85.8 | 0.00 | 8.97 |
| 175° | LTV-MPC, BO (követésre) | 2.44 / 3.25 | 0 / 10 | 0.47 | 0 | 32.9 | 0.00 | – |
| 175° | RL (±180°-on tanítva) | 5.03 / 10.70 | 0 / 10 | 0.60 | 0 | – | – | – |
| 180° | LTV-MPC, Bryson | 10.10 / 12.65 | 5 / 10 | 4.13 | 5 | 59.6 | 0.00 | – |
| 180° | NMPC, Bryson | 3.38 / 3.55 | 0 / 10 | 4.12 | 0 | 24.7 | 0.00 | 8.40 |
| 180° | LTV-MPC, BO (követésre) | 2.92 / 3.60 | 0 / 10 | 0.56 | 0 | 36.0 | 0.00 | – |
| 180° | RL (±180°-on tanítva) | 5.74 / 11.95 | 0 / 10 | 0.61 | 0 | – | – | – |

# Visszatérés nagy kezdeti hibából

Beállási idő: az első pillanat, amelytől a pozícióhiba 1 cm, az irányhiba 5° alatt marad legalább 2 s-ig (metrics.settling_time); átlag a beállt pályákon, zárójelben a beállt pályák száma. Megfigyelési zajjal, 0.1 m/s, az eltolás a referenciára merőlegesen balra.

| kezdeti hiba | LTV-MPC | NMPC | RL | LTV-MPC (az NMPC súlyaival) |
|---|---|---|---|---|
| 30 cm, 45° | 1.47 s (6/6) | 1.45 s (6/6) | 1.25 s (6/6) | 1.45 s (6/6) |
| 30 cm, 90° | 2.00 s (6/6) | 1.53 s (6/6) | 1.46 s (6/6) | 1.77 s (6/6) |
| 30 cm, 135° | 2.75 s (6/6) | 2.22 s (6/6) | 2.76 s (6/6) | 2.52 s (6/6) |
| 30 cm, 170° | 3.27 s (6/6) | 2.66 s (6/6) | 3.49 s (6/6) | 3.05 s (6/6) |
| 100 cm, 45° | 4.44 s (6/6) | 3.98 s (6/6) | 4.63 s (6/6) | 4.40 s (6/6) |
| 100 cm, 90° | 5.54 s (6/6) | 3.82 s (6/6) | 6.50 s (6/6) | 5.67 s (6/6) |
| 100 cm, 135° | 7.17 s (6/6) | 3.93 s (6/6) | 6.67 s (6/6) | 12.14 s (4/6) |
| 100 cm, 170° | 8.90 s (6/6) | 3.86 s (6/6) | 6.56 s (6/6) | – (0/6) |

## A beállás módja

Pozíció- és irány-beállás külön (csak a saját sáv, 2 s-ig), átlag a pályákon; eltávolodás: a legnagyobb távolság a kezdeti fölött, a pályák maximuma.

| kezdeti hiba | LTV-MPC: pozíció / irány [s], eltávolodás [mm] | NMPC: pozíció / irány [s], eltávolodás [mm] | RL: pozíció / irány [s], eltávolodás [mm] | LTV-MPC (az NMPC súlyaival): pozíció / irány [s], eltávolodás [mm] |
|---|---|---|---|---|
| 30 cm, 45° | 1.47 / 1.17, 0 | 1.45 / 1.17, 0 | 1.25 / 1.11, 0 | 1.45 / 1.18, 0 |
| 30 cm, 90° | 2.00 / 1.68, 3 | 1.53 / 1.33, 0 | 1.22 / 1.42, 0 | 1.77 / 1.53, 1 |
| 30 cm, 135° | 2.75 / 2.39, 30 | 2.22 / 1.99, 13 | 1.33 / 2.76, 0 | 2.52 / 2.28, 28 |
| 30 cm, 170° | 3.27 / 2.95, 59 | 2.66 / 2.47, 21 | 1.56 / 3.49, 0 | 3.05 / 2.82, 53 |
| 100 cm, 45° | 4.44 / 3.11, 0 | 3.98 / 3.57, 0 | 4.63 / 4.10, 0 | 4.40 / 3.11, 0 |
| 100 cm, 90° | 5.54 / 3.47, 100 | 3.82 / 3.64, 0 | 5.17 / 6.50, 0 | 5.67 / 3.49, 165 |
| 100 cm, 135° | 7.17 / 4.62, 421 | 3.93 / 3.74, 0 | 5.82 / 6.67, 0 | 12.14 / 6.49, 998 |
| 100 cm, 170° | 8.90 / 5.55, 755 | 3.86 / 3.66, 0 | 5.27 / 6.56, 0 | – / –, 1000 |

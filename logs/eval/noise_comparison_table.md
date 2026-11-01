### Tanítási zajjal mindkét irányítón (--obs_noise)

| típus | irányító | pozíció átlag / max [mm] | sebesség RMS [mm/s] | ψ̇ RMS [°/s] | irány RMS [°] | nyomaték RMS [mNm] | kerék > 8.06 rad/s [% lépés] | elveszett |
|---|---|---|---|---|---|---|---|---|
| sima | MPC, Bryson | 3.84 / 7.0 | 10.6 | 1.7 | 0.10 | 7.0 | 0 | 0 |
| sima | MPC, BO | 2.83 / 9.1 | 99.3 | 12.4 | 0.38 | 63.7 | 44 | 0 |
| sima | RL, 2 kernel | 1.87 / 5.0 | 7.1 | 5.2 | 0.32 | 8.0 | 0 | 0 |
| sima | RL, 3 kernel (7 mm) | 1.13 / 4.5 | 17.6 | 46.6 | 1.33 | 24.5 | 80 | 0 |
| sima | RL, 4 kernel (7 + 1.7 mm) | 1.44 / 5.4 | 37.6 | 60.8 | 2.16 | 36.7 | 91 | 0 |
| éles sarkú | MPC, Bryson | 3.72 / 6.9 | 11.1 | 1.2 | 0.07 | 7.7 | 0 | 0 |
| éles sarkú | MPC, BO | 2.82 / 9.3 | 101.7 | 12.6 | 0.37 | 66.2 | 46 | 0 |
| éles sarkú | RL, 2 kernel | 1.79 / 7.5 | 10.3 | 5.5 | 0.30 | 8.2 | 0 | 0 |
| éles sarkú | RL, 3 kernel (7 mm) | 1.23 / 6.5 | 19.1 | 46.9 | 1.35 | 23.4 | 77 | 0 |
| éles sarkú | RL, 4 kernel (7 + 1.7 mm) | 1.44 / 8.8 | 40.1 | 59.9 | 2.15 | 37.3 | 90 | 0 |
| nagy görbületű | MPC, Bryson | 4.02 / 7.1 | 11.6 | 1.5 | 0.12 | 7.4 | 0 | 0 |
| nagy görbületű | MPC, BO | 2.84 / 8.7 | 100.8 | 12.1 | 0.37 | 65.0 | 47 | 0 |
| nagy görbületű | RL, 2 kernel | 1.98 / 4.2 | 7.7 | 5.1 | 0.33 | 8.4 | 0 | 0 |
| nagy görbületű | RL, 3 kernel (7 mm) | 1.30 / 4.1 | 18.0 | 46.4 | 1.37 | 24.8 | 76 | 0 |
| nagy görbületű | RL, 4 kernel (7 + 1.7 mm) | 1.65 / 4.3 | 37.7 | 60.8 | 2.15 | 36.7 | 89 | 0 |

Átlag: a típus pályáinak átlaga (pozíció: a pályánkénti átlagos hiba átlaga), max: a legnagyobb a pályák közül. Ablak: a referencia mozgásának végéig (metrics.py).

### Zaj nélkül (ideális szenzor)

| típus | irányító | pozíció átlag / max [mm] | sebesség RMS [mm/s] | ψ̇ RMS [°/s] | irány RMS [°] | nyomaték RMS [mNm] | kerék > 8.06 rad/s [% lépés] | elveszett |
|---|---|---|---|---|---|---|---|---|
| sima | MPC, Bryson | 3.79 / 5.8 | 4.1 | 1.6 | 0.10 | 4.9 | 0 | 0 |
| sima | MPC, BO | 0.42 / 0.9 | 6.2 | 4.7 | 0.05 | 7.0 | 0 | 0 |
| sima | RL, 2 kernel | 1.69 / 4.4 | 3.7 | 3.1 | 0.31 | 7.1 | 0 | 0 |
| sima | RL, 3 kernel (7 mm) | 0.84 / 3.6 | 11.2 | 47.4 | 1.32 | 23.0 | 85 | 0 |
| sima | RL, 4 kernel (7 + 1.7 mm) | 1.25 / 4.4 | 32.7 | 62.3 | 2.15 | 35.3 | 92 | 0 |
| éles sarkú | MPC, Bryson | 3.68 / 6.4 | 4.8 | 1.3 | 0.05 | 5.9 | 0 | 0 |
| éles sarkú | MPC, BO | 0.42 / 1.0 | 6.9 | 7.6 | 0.04 | 8.9 | 0 | 0 |
| éles sarkú | RL, 2 kernel | 1.70 / 7.3 | 8.3 | 3.5 | 0.29 | 7.3 | 0 | 0 |
| éles sarkú | RL, 3 kernel (7 mm) | 0.99 / 6.3 | 14.3 | 47.3 | 1.33 | 21.6 | 80 | 0 |
| éles sarkú | RL, 4 kernel (7 + 1.7 mm) | 1.29 / 8.3 | 36.4 | 61.2 | 2.16 | 36.4 | 90 | 0 |
| nagy görbületű | MPC, Bryson | 3.92 / 5.6 | 6.0 | 1.3 | 0.13 | 5.5 | 0 | 0 |
| nagy görbületű | MPC, BO | 0.46 / 0.9 | 6.4 | 3.5 | 0.04 | 7.1 | 0 | 0 |
| nagy görbületű | RL, 2 kernel | 1.79 / 3.7 | 4.5 | 3.1 | 0.33 | 7.5 | 0 | 0 |
| nagy görbületű | RL, 3 kernel (7 mm) | 1.13 / 4.4 | 11.9 | 47.1 | 1.36 | 23.9 | 80 | 0 |
| nagy görbületű | RL, 4 kernel (7 + 1.7 mm) | 1.49 / 4.2 | 33.2 | 61.9 | 2.16 | 36.0 | 90 | 0 |

Átlag: a típus pályáinak átlaga (pozíció: a pályánkénti átlagos hiba átlaga), max: a legnagyobb a pályák közül. Ablak: a referencia mozgásának végéig (metrics.py).


### A pályán indulva, zajjal (--obs_noise)

| típus | irányító | pozíció átlag / max [mm] | sebesség RMS [mm/s] | ψ̇ RMS [°/s] | irány RMS [°] | nyomaték RMS [mNm] | kerék > 8.06 rad/s [% lépés] | elveszett |
|---|---|---|---|---|---|---|---|---|
| sima | LTV-MPC | 2.47 / 7.7 | 87.4 | 11.6 | 0.27 | 54.8 | 29 | 0 |
| sima | NMPC | 2.48 / 7.8 | 87.7 | 11.6 | 0.28 | 54.7 | 30 | 0 |
| éles sarkú | LTV-MPC | 2.45 / 7.2 | 89.1 | 11.5 | 0.27 | 56.3 | 30 | 0 |
| éles sarkú | NMPC | 2.48 / 7.3 | 90.1 | 11.5 | 0.28 | 57.1 | 30 | 0 |
| nagy görbületű | LTV-MPC | 2.50 / 7.8 | 88.6 | 11.2 | 0.29 | 55.2 | 31 | 0 |
| nagy görbületű | NMPC | 2.50 / 8.1 | 88.5 | 11.7 | 0.27 | 55.2 | 30 | 0 |

Átlag: a típus pályáinak átlaga (pozíció: a pályánkénti átlagos hiba átlaga), max: a legnagyobb a pályák közül. Ablak: a referencia mozgásának végéig (metrics.py).

### 30 cm oldalra + 30° irányhibával indulva, zajjal: a beállás után

| típus | irányító | beállás átlag / max [s] | nem állt be | pozíció átlag / max [mm] | sebesség RMS [mm/s] | ψ̇ RMS [°/s] | irány RMS [°] | nyomaték RMS [mNm] | kerék > 8.06 rad/s [% lépés] | elveszett |
|---|---|---|---|---|---|---|---|---|---|---|
| sima | LTV-MPC | 1.14 / 1.20 | 0 | 2.49 / 7.6 | 87.7 | 11.5 | 0.27 | 54.7 | 30 | 0 |
| sima | NMPC | 1.08 / 1.15 | 0 | 2.50 / 8.6 | 87.4 | 11.6 | 0.28 | 54.5 | 29 | 0 |
| éles sarkú | LTV-MPC | 1.15 / 1.20 | 0 | 2.49 / 7.2 | 89.8 | 11.6 | 0.30 | 57.0 | 31 | 0 |
| éles sarkú | NMPC | 1.12 / 1.20 | 0 | 2.50 / 7.6 | 89.0 | 12.0 | 0.30 | 56.3 | 29 | 0 |
| nagy görbületű | LTV-MPC | 1.35 / 1.60 | 0 | 2.55 / 7.3 | 88.6 | 11.5 | 0.29 | 55.5 | 31 | 0 |
| nagy görbületű | NMPC | 1.13 / 1.40 | 0 | 2.59 / 9.4 | 88.6 | 11.7 | 0.30 | 55.2 | 33 | 0 |

Átlag: a típus pályáinak átlaga (pozíció: a pályánkénti átlagos hiba átlaga), max: a legnagyobb a pályák közül. Ablak: a referencia mozgásának végéig (metrics.py); a beállástól (1 cm és 2° alatt legalább 2 s; metrics.settling_time), a be nem állt futások nélkül.

### 30 cm oldalra + 120° irányhibával indulva, zajjal: a beállás után

| típus | irányító | beállás átlag / max [s] | nem állt be | pozíció átlag / max [mm] | sebesség RMS [mm/s] | ψ̇ RMS [°/s] | irány RMS [°] | nyomaték RMS [mNm] | kerék > 8.06 rad/s [% lépés] | elveszett |
|---|---|---|---|---|---|---|---|---|---|---|
| sima | LTV-MPC | 1.61 / 1.85 | 0 | 2.49 / 7.9 | 88.0 | 11.4 | 0.27 | 54.9 | 30 | 0 |
| sima | NMPC | 1.56 / 1.75 | 0 | 2.50 / 8.9 | 87.6 | 11.3 | 0.28 | 54.7 | 30 | 0 |
| éles sarkú | LTV-MPC | 1.80 / 1.95 | 0 | 2.51 / 7.9 | 89.6 | 11.8 | 0.30 | 55.9 | 28 | 0 |
| éles sarkú | NMPC | 1.48 / 1.60 | 0 | 2.48 / 6.8 | 89.7 | 11.8 | 0.29 | 56.4 | 29 | 0 |
| nagy görbületű | LTV-MPC | 1.88 / 2.25 | 0 | 2.58 / 8.9 | 88.8 | 11.0 | 0.28 | 56.1 | 30 | 0 |
| nagy görbületű | NMPC | 1.75 / 2.30 | 0 | 2.57 / 7.7 | 88.3 | 11.5 | 0.29 | 56.0 | 30 | 0 |

Átlag: a típus pályáinak átlaga (pozíció: a pályánkénti átlagos hiba átlaga), max: a legnagyobb a pályák közül. Ablak: a referencia mozgásának végéig (metrics.py); a beállástól (1 cm és 2° alatt legalább 2 s; metrics.settling_time), a be nem állt futások nélkül.


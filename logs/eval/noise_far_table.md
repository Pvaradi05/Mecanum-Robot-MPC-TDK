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

### 50 cm oldalra + 120° irányhibával indulva, zajjal: a beállás után

| típus | irányító | beállás átlag / max [s] | nem állt be | pozíció átlag / max [mm] | sebesség RMS [mm/s] | ψ̇ RMS [°/s] | irány RMS [°] | nyomaték RMS [mNm] | kerék > 8.06 rad/s [% lépés] | elveszett |
|---|---|---|---|---|---|---|---|---|---|---|
| sima | LTV-MPC | 1.81 / 2.00 | 0 | 2.51 / 9.8 | 87.8 | 11.9 | 0.28 | 54.6 | 31 | 0 |
| sima | NMPC | 1.65 / 1.65 | 0 | 2.50 / 8.1 | 87.9 | 11.9 | 0.28 | 54.5 | 30 | 0 |
| éles sarkú | LTV-MPC | 1.90 / 2.05 | 0 | 2.52 / 8.7 | 89.5 | 11.8 | 0.29 | 55.7 | 29 | 0 |
| éles sarkú | NMPC | 1.67 / 1.70 | 0 | 2.49 / 7.1 | 89.4 | 11.4 | 0.27 | 56.4 | 30 | 0 |
| nagy görbületű | LTV-MPC | 2.27 / 3.15 | 0 | 2.56 / 8.2 | 89.3 | 11.4 | 0.29 | 55.8 | 30 | 0 |
| nagy görbületű | NMPC | 1.88 / 2.55 | 0 | 2.57 / 7.4 | 88.9 | 11.3 | 0.27 | 55.5 | 33 | 0 |

Átlag: a típus pályáinak átlaga (pozíció: a pályánkénti átlagos hiba átlaga), max: a legnagyobb a pályák közül. Ablak: a referencia mozgásának végéig (metrics.py); a beállástól (1 cm és 2° alatt legalább 2 s; metrics.settling_time), a be nem állt futások nélkül.

### 100 cm oldalra + 120° irányhibával indulva, zajjal: a beállás után

| típus | irányító | beállás átlag / max [s] | nem állt be | pozíció átlag / max [mm] | sebesség RMS [mm/s] | ψ̇ RMS [°/s] | irány RMS [°] | nyomaték RMS [mNm] | kerék > 8.06 rad/s [% lépés] | elveszett |
|---|---|---|---|---|---|---|---|---|---|---|
| sima | LTV-MPC | 4.22 / 4.30 | 0 | 2.53 / 8.0 | 87.7 | 11.4 | 0.27 | 54.9 | 30 | 0 |
| sima | NMPC | 3.06 / 3.10 | 0 | 2.51 / 7.7 | 87.4 | 11.6 | 0.28 | 54.6 | 29 | 0 |
| éles sarkú | LTV-MPC | 4.38 / 4.55 | 0 | 2.51 / 7.2 | 90.8 | 11.0 | 0.29 | 56.7 | 31 | 0 |
| éles sarkú | NMPC | 3.17 / 3.25 | 0 | 2.49 / 7.3 | 89.4 | 12.1 | 0.28 | 56.6 | 30 | 0 |
| nagy görbületű | LTV-MPC | 4.70 / 5.25 | 0 | 2.57 / 6.6 | 89.8 | 11.4 | 0.28 | 55.7 | 32 | 0 |
| nagy görbületű | NMPC | 3.48 / 4.75 | 0 | 2.58 / 7.3 | 90.1 | 11.2 | 0.30 | 55.9 | 33 | 0 |

Átlag: a típus pályáinak átlaga (pozíció: a pályánkénti átlagos hiba átlaga), max: a legnagyobb a pályák közül. Ablak: a referencia mozgásának végéig (metrics.py); a beállástól (1 cm és 2° alatt legalább 2 s; metrics.settling_time), a be nem állt futások nélkül.


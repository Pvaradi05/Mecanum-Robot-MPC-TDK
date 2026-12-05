# Az LTV-MPC az NMPC súlyaival vs. a saját súlyaival

Csak meglévő futásokból (`tools/report_ltv_weights.py`). Saját súlyok: a Bryson-indexes BO legjobbja (#48); NMPC-súlyok: az NMPC BO-jának legjobbja, ami az LTV BO-jában a #49-es próba volt. Az NMPC az összevetéshez (ugyanazok a súlyok, nemlineáris modell).

## Súlyok

| | q_pos | q_ψ | q_v | q_ω | r |
|---|---|---|---|---|---|
| LTV-MPC, saját súlyok | 8111 | 104960 | 13.5 | 129 | 400 |
| LTV-MPC, NMPC-súlyok | 10275 | 1490 | 26.5 | 0.409 | 400 |
| arány (saját / NMPC) | 0.79 | 70 | 0.51 | 315 | 1 |

## 1. A hangolás célfüggvénye (a hangolópályákon, zajjal)

Zárt hurkú Bryson-index: a pályák átlaga indulásonként, J = a három indulás mértani közepe (kisebb = jobb).

| | J | a pályán | 30 cm + 90° | 30 cm + 150° | követési RMSE (a pályán) [mm] |
|---|---|---|---|---|---|
| LTV-MPC, saját súlyok | 59.11 | 1.006 | 275 | 748 | 3.03 |
| LTV-MPC, NMPC-súlyok | 59.34 | 0.973 | 278 | 772 | 2.85 |
| eltérés | +0.4 % | -3.2 % | +1.3 % | +3.2 % | -5.9 % |

## 2. Követés (2. végső kiértékelés: a pályán indulva, zajjal, a 10 tesztpálya RMSE-jének átlaga)

| sebesség | szabályzó | pozíció [mm] | lemaradás [mm] | keresztirányú [mm] | irány [°] | ψ̇ [°/s] | nyomaték medián / 99. pc [mNm] |
|---|---|---|---|---|---|---|---|
| 0.05 m/s | LTV-MPC, saját súlyok | 1.72 | 1.56 | 0.72 | 0.104 | 2.66 | 3.5 / 13.1 |
| 0.05 m/s | LTV-MPC, NMPC-súlyok | 1.62 | 1.46 | 0.71 | 0.113 | 2.56 | 3.6 / 13.9 |
| 0.05 m/s | NMPC (viszonyítás) | 1.63 | 1.47 | 0.70 | 0.111 | 2.54 | 3.7 / 13.8 |
| 0.05 m/s | eltérés (NMPC-súlyok vs. saját) | -5.8 % | -6.8 % | -1.0 % | +8.4 % | -3.7 % | +6.3 % (99. pc) |
| 0.10 m/s | LTV-MPC, saját súlyok | 3.30 | 3.17 | 0.90 | 0.078 | 2.66 | 4.9 / 16.4 |
| 0.10 m/s | LTV-MPC, NMPC-súlyok | 3.08 | 2.94 | 0.88 | 0.082 | 2.44 | 5.0 / 17.0 |
| 0.10 m/s | NMPC (viszonyítás) | 3.08 | 2.94 | 0.87 | 0.082 | 2.46 | 5.0 / 17.0 |
| 0.10 m/s | eltérés (NMPC-súlyok vs. saját) | -6.7 % | -7.1 % | -2.1 % | +5.8 % | -8.2 % | +3.5 % (99. pc) |
| 0.12 m/s | LTV-MPC, saját súlyok | 3.85 | 3.70 | 1.01 | 0.082 | 2.71 | 5.5 / 17.2 |
| 0.12 m/s | LTV-MPC, NMPC-súlyok | 3.59 | 3.44 | 0.97 | 0.082 | 2.48 | 5.6 / 17.9 |
| 0.12 m/s | NMPC (viszonyítás) | 3.58 | 3.43 | 0.97 | 0.082 | 2.42 | 5.6 / 18.0 |
| 0.12 m/s | eltérés (NMPC-súlyok vs. saját) | -6.8 % | -7.1 % | -3.6 % | -0.6 % | -8.4 % | +4.3 % (99. pc) |

## 3. Visszatérés (1. végső kiértékelés: zajjal, 0.1 m/s, a 6 pálya)

Beállási idő: átlag a beállt pályákon (1 cm, 5°, 2 s-ig), zárójelben a beállt pályák száma; eltávolodás: a legnagyobb távolság a kezdeti fölött (a pályák maximuma).

| kezdeti hiba | LTV-MPC, saját súlyok: beállás, eltávolodás | LTV-MPC, NMPC-súlyok: beállás, eltávolodás | NMPC (viszonyítás): beállás, eltávolodás |
|---|---|---|---|
| 30 cm, 45° | 1.47 s (6/6), 0 mm | 1.45 s (6/6), 0 mm | 1.45 s (6/6), 0 mm |
| 30 cm, 90° | 2.00 s (6/6), 3 mm | 1.77 s (6/6), 1 mm | 1.53 s (6/6), 0 mm |
| 30 cm, 135° | 2.75 s (6/6), 30 mm | 2.52 s (6/6), 28 mm | 2.22 s (6/6), 13 mm |
| 30 cm, 170° | 3.27 s (6/6), 59 mm | 3.05 s (6/6), 53 mm | 2.66 s (6/6), 21 mm |
| 100 cm, 45° | 4.44 s (6/6), 0 mm | 4.40 s (6/6), 0 mm | 3.98 s (6/6), 0 mm |
| 100 cm, 90° | 5.54 s (6/6), 100 mm | 5.67 s (6/6), 165 mm | 3.82 s (6/6), 0 mm |
| 100 cm, 135° | 7.17 s (6/6), 421 mm | 12.14 s (4/6), 998 mm | 3.93 s (6/6), 0 mm |
| 100 cm, 170° | 8.90 s (6/6), 755 mm | – (0/6), 1000 mm | 3.86 s (6/6), 0 mm |

## 4. Modellhiba (3. végső kiértékelés: pozíció RMSE [mm], a 10 tesztpálya átlaga)

| paraméter | LTV-MPC, saját súlyok | LTV-MPC, NMPC-súlyok | NMPC | eltérés |
|---|---|---|---|---|
| testtömeg-skála 0.6 | 2.44 | 2.30 | 2.30 | -5.7 % |
| testtömeg-skála 0.8 | 2.86 | 2.67 | 2.67 | -6.6 % |
| testtömeg-skála 1 | 3.30 | 3.08 | 3.08 | -6.7 % |
| testtömeg-skála 1.2 | 3.75 | 3.49 | 3.49 | -6.9 % |
| testtömeg-skála 1.4 | 4.20 | 3.91 | 3.90 | -6.9 % |
| súrlódási tényező 0.3 | 3.25 | 3.03 | 3.03 | -6.8 % |
| súrlódási tényező 0.5 | 3.27 | 3.05 | 3.05 | -6.7 % |
| súrlódási tényező 0.7 | 3.29 | 3.07 | 3.07 | -6.7 % |
| súrlódási tényező 0.9 | 3.30 | 3.08 | 3.08 | -6.7 % |
| súrlódási tényező 1.1 | 3.31 | 3.09 | 3.09 | -6.6 % |

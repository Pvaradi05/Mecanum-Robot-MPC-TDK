# Az MPC súlyainak Bayes-optimalizálása (64 próba)

`tools/tune_mpc_bo.py`: zárt hurok Isaacben (eval_tracking.py), a `refs/tune_mpc` pályáin (a tanítópálya-generátorból, nem a tesztpályák): tune_polygon_000_fixed, tune_smooth_001_tangent, tune_tight_000_fixed. r = 400 rögzített.

Célfüggvény: a pályák átlagában RMSE_pos + 0.1 m · RMSE_ψ [mm] a kezdeti hiba nélküli futásokon, + 1 mm/s × az átlagos beállási idő (1 cm és 2° alatt legalább 2 s; soha vagy elveszett: 30 s) a kezdeti hibás indulásokon (y30_psi90: 0, 0.3 m, 90°, y30_psi150: 0, 0.3 m, 150°), szorozva max(1, Δu_RMS / 9.19 mNm)²-tel (a sapka a jelenlegi súlyok nyomatékváltozásának háromszorosa); elvesztett pálya: 100 mm.

## Jelenlegi és legjobb súlyok

| | q_pos | q_ψ | q_v | q_ω | s | J | RMSE polygon [mm] | RMSE smooth [mm] | RMSE tight [mm] | beállás y30_psi90 [s] | beállás y30_psi150 [s] | max [mm] | RMSE ψ [°] | Δu RMS [mNm] |
|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|
| jelenlegi | 4e+04 | 3.28e+03 | 2.5e+03 | 100 | 0 | 17.22 | 4.14 | 2.53 | 4.27 | 3.22 | 9.55 (2 nem) | 6.51 | 0.212 | 3.06 |
| legjobb (#50) | 3.75e+06 | 1e+06 | 52.5 | 10.1 | 1.06 | 2.34 | 0.55 | 0.33 | 0.56 | 1.40 | 2.13 | 1.26 | 0.052 | 8.05 |

## A legjobb 8 próba

| # | batch | q_pos | q_ψ | q_v | q_ω | s | J | követési hiba [mm] | átl. beállás [s] | Δu RMS [mNm] |
|---|---|---|---|---|---|---|---|---|---|---|
| 50 | 6 | 3.75e+06 | 1e+06 | 52.5 | 10.1 | 1.06 | 2.34 | 0.57 | 1.77 | 8.05 |
| 53 | 6 | 3.49e+06 | 1e+06 | 37.9 | 12.5 | 0 | 2.35 | 0.57 | 1.77 | 8.03 |
| 63 | 7 | 3.91e+06 | 1e+06 | 150 | 9.89 | 0.849 | 2.36 | 0.58 | 1.77 | 7.61 |
| 54 | 6 | 3.59e+06 | 1e+06 | 38.3 | 12.9 | 0 | 2.37 | 0.57 | 1.80 | 7.89 |
| 42 | 5 | 4.13e+06 | 1e+06 | 51.2 | 15.5 | 0 | 2.38 | 0.57 | 1.82 | 7.91 |
| 28 | 3 | 1e+07 | 1e+06 | 223 | 11.1 | 0 | 2.39 | 0.51 | 1.88 | 8.95 |
| 2 | 0 | 1e+07 | 1e+06 | 10 | 14.7 | 0 | 2.39 | 0.52 | 1.88 | 8.96 |
| 57 | 7 | 1e+07 | 1e+06 | 232 | 14.8 | 5.79 | 2.39 | 0.52 | 1.88 | 8.76 |

## Kompromisszum: követési hiba és beállási idő (nem dominált próbák)

| # | q_pos | q_ψ | q_v | q_ω | s | követési hiba [mm] | átl. beállás [s] |
|---|---|---|---|---|---|---|---|
| 27 | 1.2e+06 | 1e+06 | 140 | 8.78 | 0 | 0.71 | 1.75 |
| 50 | 3.75e+06 | 1e+06 | 52.5 | 10.1 | 1.06 | 0.57 | 1.77 |
| 24 | 1e+07 | 1e+06 | 432 | 0.1 | 0 | 0.53 | 1.79 |
| 25 | 1e+07 | 1e+06 | 142 | 2.26 | 0 | 0.51 | 1.82 |
| 31 | 1e+07 | 1e+06 | 10 | 0.1 | 0 | 0.50 | 1.84 |

## Melyik paraméter számít (a GP hosszskálái, egységkockában: kicsi = érzékeny)

| q_pos | q_psi | q_v | q_omega | s |
|---|---|---|---|---|
| 1.13 | 0.94 | 1.52 | 0.92 | 3.00 |

A legjobb súlyok az eval_tracking.py-nak:

```
--mpc_Q 3.75027e+06 3.75027e+06 1e+06 52.5064 52.5064 10.0695 --mpc_R 400 --mpc_S 1.06112
```

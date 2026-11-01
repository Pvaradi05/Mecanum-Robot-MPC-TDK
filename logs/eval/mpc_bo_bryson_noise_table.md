# Az MPC súlyainak Bayes-optimalizálása (64 próba)

`tools/tune_mpc_bo.py`: zárt hurok Isaacben (eval_tracking.py), a `refs/tune_mpc` pályáin (a tanítópálya-generátorból, nem a tesztpályák): tune_polygon_000_fixed, tune_smooth_001_tangent, tune_tight_000_fixed. r = 400 rögzített; s nincs (S = 0, az MPC-ben 2026-10-28 óta), csak a 4 Q-paraméter.

Célfüggvény: a zárt hurkú Bryson-index: futásonként az MPC lépésköltségének időátlaga a Bryson-súlyokkal, z̃ᵀ Q_B z̃ + ũᵀ R ũ (5 mm, 1°, 20 mm/s, 0.1 rad/s, 50 mNm; a valódi állapot hibái, ũ = u − a referencianyomaték) a referencia mozgásának végéig; elvesztett futás: a hiányzó lépésekre az 1 m-es eltérés pozíciótagja. Az indulás pályáinak átlaga, az indulások mértani közepe (track: 0, 0 m, 0°, y30_psi90: 0, 0.3 m, 90°, y30_psi150: 0, 0.3 m, 150°). Kiértékelési opciók: `--obs_noise`.

## Jelenlegi és legjobb súlyok

| | q_pos | q_ψ | q_v | q_ω | s | J | RMSE polygon [mm] | RMSE smooth [mm] | RMSE tight [mm] | beállás y30_psi90 [s] | beállás y30_psi150 [s] | max [mm] | RMSE ψ [°] | Δu RMS [mNm] |
|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|
| jelenlegi | 4e+04 | 3.28e+03 | 2.5e+03 | 100 | 0 | 271.94 | 4.23 | 2.64 | 4.25 | 3.20 | 10.15 (2 nem) | 6.96 | 0.223 | 9.18 |
| legjobb (#48) | 8.11e+03 | 1.05e+05 | 13.5 | 129 | 0 | 59.11 | 3.56 | 2.10 | 3.43 | 1.85 | 2.70 | 5.69 | 0.107 | 7.69 |

## A legjobb 8 próba

| # | batch | q_pos | q_ψ | q_v | q_ω | s | J | követési hiba [mm] | átl. beállás [s] | Δu RMS [mNm] |
|---|---|---|---|---|---|---|---|---|---|---|
| 48 | 6 | 8.11e+03 | 1.05e+05 | 13.5 | 129 | 0 | 59.11 | 3.22 | 2.27 | 7.69 |
| 49 | 6 | 1.03e+04 | 1.49e+03 | 26.5 | 0.409 | 0 | 59.34 | 3.06 | 2.12 | 8.22 |
| 40 | 5 | 9.09e+03 | 794 | 44.6 | 0.1 | 0 | 59.43 | 3.23 | 2.12 | 7.46 |
| 46 | 5 | 1.16e+04 | 1.4e+03 | 62.4 | 0.1 | 0 | 59.89 | 3.02 | 2.18 | 8.48 |
| 50 | 6 | 8.39e+03 | 4.68e+04 | 10 | 72.9 | 0 | 60.02 | 3.13 | 2.18 | 7.83 |
| 42 | 5 | 7.36e+03 | 5.77e+04 | 37.5 | 115 | 0 | 60.30 | 3.38 | 2.26 | 7.28 |
| 44 | 5 | 1.53e+04 | 1.05e+03 | 86.4 | 0.1 | 0 | 60.35 | 2.77 | 2.14 | 9.09 |
| 32 | 4 | 1.39e+04 | 2.02e+03 | 59.7 | 0.1 | 0 | 60.36 | 2.83 | 2.17 | 9.10 |

## Kompromisszum: követési hiba és beállási idő (nem dominált próbák)

| # | q_pos | q_ψ | q_v | q_ω | s | követési hiba [mm] | átl. beállás [s] |
|---|---|---|---|---|---|---|---|
| 38 | 1e+07 | 1e+06 | 21.8 | 0.1 | 0 | 3.77 | 1.78 |
| 1 | 2.53e+06 | 4.91e+05 | 429 | 6.65 | 0 | 2.78 | 1.84 |
| 21 | 8.02e+04 | 1.08e+05 | 10 | 0.1 | 0 | 1.99 | 1.88 |
| 63 | 7.35e+04 | 1.84e+04 | 87 | 0.728 | 0 | 1.98 | 2.00 |

## A Bryson-index tagjai (az indulás pályáinak átlaga)

| | indulás | index | pozíció | irány | sebesség | ψ̇ | nyomaték |
|---|---|---|---|---|---|---|---|
| jelenlegi | track | 1.09 | 0.59 | 0.0543 | 0.285 | 0.083 | 0.0751 |
| jelenlegi | y30_psi90 | 628 | 226 | 374 | 15.5 | 4.32 | 8.2 |
| jelenlegi | y30_psi150 | 2.94e+04 | 2.72e+04 | 2.03e+03 | 32.2 | 3.84 | 124 |
| legjobb (#48) | track | 1.01 | 0.397 | 0.0114 | 0.282 | 0.249 | 0.066 |
| legjobb (#48) | y30_psi90 | 275 | 106 | 141 | 6.91 | 5.93 | 14.6 |
| legjobb (#48) | y30_psi150 | 748 | 200 | 487 | 7.28 | 11.4 | 41.1 |

## Melyik paraméter számít (a GP hosszskálái, egységkockában: kicsi = érzékeny)

| q_pos | q_psi | q_v | q_omega |
|---|---|---|---|
| 0.54 | 0.51 | 1.39 | 1.13 |

A legjobb súlyok az eval_tracking.py-nak:

```
--mpc_Q 8110.79 8110.79 104960 13.4842 13.4842 128.802 --mpc_R 400 --mpc_S 0
```

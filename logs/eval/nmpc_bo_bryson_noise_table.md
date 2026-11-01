# Az NMPC súlyainak Bayes-optimalizálása (32 próba)

`tools/tune_mpc_bo.py`: zárt hurok Isaacben (eval_tracking.py), a `refs/tune_mpc` pályáin (a tanítópálya-generátorból, nem a tesztpályák): tune_polygon_000_fixed, tune_smooth_001_tangent, tune_tight_000_fixed. r = 400 rögzített; s nincs (az NMPC költségében nincs nyomatékváltozás-tag), csak a 4 Q-paraméter.

Célfüggvény: a zárt hurkú Bryson-index: futásonként az MPC lépésköltségének időátlaga a Bryson-súlyokkal, z̃ᵀ Q_B z̃ + ũᵀ R ũ (5 mm, 1°, 20 mm/s, 0.1 rad/s, 50 mNm; a valódi állapot hibái, ũ = u − a referencianyomaték) a referencia mozgásának végéig; elvesztett futás: a hiányzó lépésekre az 1 m-es eltérés pozíciótagja. Az indulás pályáinak átlaga, az indulások mértani közepe (track: 0, 0 m, 0°, y30_psi90: 0, 0.3 m, 90°, y30_psi150: 0, 0.3 m, 150°). Kiértékelési opciók: `--obs_noise`.

## Jelenlegi és legjobb súlyok

| | q_pos | q_ψ | q_v | q_ω | s | J | RMSE polygon [mm] | RMSE smooth [mm] | RMSE tight [mm] | beállás y30_psi90 [s] | beállás y30_psi150 [s] | max [mm] | RMSE ψ [°] | Δu RMS [mNm] |
|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|
| jelenlegi | 4e+04 | 3.28e+03 | 2.5e+03 | 100 | 0 | 67.50 | 4.23 | 2.64 | 4.26 | 2.48 | 2.90 | 7.04 | 0.222 | 9.20 |
| legjobb (#2) | 1.03e+04 | 1.49e+03 | 26.5 | 0.409 | 0 | 52.23 | 3.24 | 1.89 | 3.30 | 1.45 | 2.35 | 5.66 | 0.110 | 8.32 |

## A legjobb 8 próba

| # | batch | q_pos | q_ψ | q_v | q_ω | s | J | követési hiba [mm] | átl. beállás [s] | Δu RMS [mNm] |
|---|---|---|---|---|---|---|---|---|---|---|
| 2 | 0 | 1.03e+04 | 1.49e+03 | 26.5 | 0.409 | 0 | 52.23 | 3.01 | 1.90 | 8.32 |
| 30 | 3 | 2.14e+04 | 1.56e+03 | 264 | 0.848 | 0 | 52.49 | 2.82 | 1.97 | 9.74 |
| 4 | 0 | 1.16e+04 | 1.4e+03 | 62.4 | 0.1 | 0 | 52.52 | 2.98 | 1.89 | 8.31 |
| 1 | 0 | 8.11e+03 | 1.05e+05 | 13.5 | 129 | 0 | 53.40 | 3.24 | 1.91 | 7.73 |
| 7 | 0 | 1.21e+04 | 4.41e+04 | 49.8 | 121 | 0 | 53.44 | 2.96 | 2.00 | 8.62 |
| 3 | 0 | 9.09e+03 | 794 | 44.6 | 0.1 | 0 | 53.51 | 3.23 | 1.99 | 7.66 |
| 27 | 3 | 1.03e+04 | 7.93e+03 | 52.8 | 4.42 | 0 | 54.42 | 3.12 | 1.93 | 8.56 |
| 6 | 0 | 1.8e+04 | 1.86e+04 | 184 | 113 | 0 | 57.37 | 2.90 | 2.16 | 9.23 |

## Kompromisszum: követési hiba és beállási idő (nem dominált próbák)

| # | q_pos | q_ψ | q_v | q_ω | s | követési hiba [mm] | átl. beállás [s] |
|---|---|---|---|---|---|---|---|
| 8 | 2.53e+06 | 4.91e+05 | 429 | 6.65 | 0 | 2.80 | 1.57 |
| 22 | 6.73e+04 | 1e+06 | 130 | 13.8 | 0 | 2.04 | 1.68 |
| 18 | 8.74e+04 | 3.26e+04 | 195 | 1.94 | 0 | 1.95 | 1.73 |

## A Bryson-index tagjai (az indulás pályáinak átlaga)

| | indulás | index | pozíció | irány | sebesség | ψ̇ | nyomaték |
|---|---|---|---|---|---|---|---|
| jelenlegi | track | 1.1 | 0.591 | 0.0521 | 0.284 | 0.0942 | 0.0752 |
| jelenlegi | y30_psi90 | 383 | 67.9 | 303 | 4.69 | 4.21 | 3.32 |
| jelenlegi | y30_psi150 | 732 | 78.4 | 635 | 4.6 | 8.81 | 5.08 |
| legjobb (#2) | track | 0.963 | 0.344 | 0.0124 | 0.317 | 0.218 | 0.0726 |
| legjobb (#2) | y30_psi90 | 209 | 62.4 | 123 | 7.35 | 6.66 | 10 |
| legjobb (#2) | y30_psi150 | 707 | 162 | 489 | 6.92 | 10.9 | 37.5 |

## Melyik paraméter számít (a GP hosszskálái, egységkockában: kicsi = érzékeny)

| q_pos | q_psi | q_v | q_omega |
|---|---|---|---|
| 0.52 | 1.25 | 1.16 | 1.35 |

A legjobb súlyok az eval_tracking.py-nak:

```
--mpc_Q 10274.7 10274.7 1489.69 26.5071 26.5071 0.40873 --mpc_R 400 --mpc_S 0
```

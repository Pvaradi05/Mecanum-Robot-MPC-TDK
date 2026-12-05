# Az OF-NMPC súlyainak Bayes-optimalizálása (32 próba)

`tools/tune_mpc_bo.py`: zárt hurok Isaacben (eval_tracking.py), a `refs/tune_mpc` pályáin (a tanítópálya-generátorból, nem a tesztpályák): tune_polygon_000_fixed, tune_smooth_001_tangent, tune_tight_000_fixed. r = 400 rögzített; s nincs (az NMPC költségében nincs nyomatékváltozás-tag), csak a 4 Q-paraméter.

Célfüggvény: a zárt hurkú Bryson-index: futásonként az MPC lépésköltségének időátlaga a Bryson-súlyokkal, z̃ᵀ Q_B z̃ + ũᵀ R ũ (5 mm, 1°, 20 mm/s, 0.1 rad/s, 50 mNm; a valódi állapot hibái, ũ = u − a referencianyomaték) a referencia mozgásának végéig; elvesztett futás: a hiányzó lépésekre az 1 m-es eltérés pozíciótagja. Az indulás pályáinak átlaga, az indulások mértani közepe (track: 0, 0 m, 0°, y30_psi90: 0, 0.3 m, 90°, y30_psi150: 0, 0.3 m, 150°). Kiértékelési opciók: `--obs_noise --kit_args '--portable-root /home/peter.varadi@egroup.hu/.cache/isaacsim_portable' --of_lambda 0.02`.

## Jelenlegi és legjobb súlyok

| | q_pos | q_ψ | q_v | q_ω | s | J | RMSE polygon [mm] | RMSE smooth [mm] | RMSE tight [mm] | beállás y30_psi90 [s] | beállás y30_psi150 [s] | max [mm] | RMSE ψ [°] | Δu RMS [mNm] |
|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|
| jelenlegi | 4e+04 | 3.28e+03 | 2.5e+03 | 100 | 0 | 63.86 | 3.20 | 1.11 | 1.88 | 9.47 | 11.00 | 6.72 | 0.151 | 9.20 |
| legjobb (#2) | 1.03e+04 | 1.49e+03 | 26.5 | 0.409 | 0 | 53.21 | 2.48 | 0.98 | 1.65 | 7.42 | 10.23 | 6.74 | 0.093 | 8.39 |

## A legjobb 8 próba

| # | batch | q_pos | q_ψ | q_v | q_ω | s | J | követési hiba [mm] | átl. beállás [s] | Δu RMS [mNm] |
|---|---|---|---|---|---|---|---|---|---|---|
| 2 | 0 | 1.03e+04 | 1.49e+03 | 26.5 | 0.409 | 0 | 53.21 | 1.87 | 8.82 | 8.39 |
| 3 | 0 | 9.09e+03 | 794 | 44.6 | 0.1 | 0 | 53.51 | 1.97 | 9.08 | 7.75 |
| 1 | 0 | 8.11e+03 | 1.05e+05 | 13.5 | 129 | 0 | 53.78 | 1.92 | 8.84 | 7.78 |
| 4 | 0 | 1.16e+04 | 1.4e+03 | 62.4 | 0.1 | 0 | 53.92 | 1.86 | 8.83 | 8.39 |
| 7 | 0 | 1.21e+04 | 4.41e+04 | 49.8 | 121 | 0 | 54.10 | 1.84 | 9.14 | 8.70 |
| 6 | 0 | 1.8e+04 | 1.86e+04 | 184 | 113 | 0 | 58.81 | 1.77 | 9.88 | 9.27 |
| 5 | 0 | 2.68e+04 | 7.81e+03 | 678 | 107 | 0 | 60.80 | 1.89 | 10.10 | 9.34 |
| 28 | 3 | 1e+07 | 9.75e+04 | 3.16e+05 | 144 | 0 | 61.32 | 1.76 | 9.05 | 11.93 |

## Kompromisszum: követési hiba és beállási idő (nem dominált próbák)

| # | q_pos | q_ψ | q_v | q_ω | s | követési hiba [mm] | átl. beállás [s] |
|---|---|---|---|---|---|---|---|
| 8 | 2.53e+06 | 4.91e+05 | 429 | 6.65 | 0 | 2.74 | 8.37 |
| 19 | 7.54e+04 | 1e+06 | 560 | 0.1 | 0 | 1.60 | 8.62 |
| 12 | 2.45e+05 | 3.87e+04 | 3.49e+03 | 298 | 0 | 1.54 | 10.14 |

## A Bryson-index tagjai (az indulás pályáinak átlaga)

| | indulás | index | pozíció | irány | sebesség | ψ̇ | nyomaték |
|---|---|---|---|---|---|---|---|
| jelenlegi | track | 0.676 | 0.2 | 0.0251 | 0.282 | 0.0925 | 0.0757 |
| jelenlegi | y30_psi90 | 458 | 74 | 365 | 5.68 | 6.93 | 5.8 |
| jelenlegi | y30_psi150 | 842 | 91.4 | 723 | 5.48 | 13.1 | 9.31 |
| legjobb (#2) | track | 0.749 | 0.131 | 0.00801 | 0.329 | 0.207 | 0.0732 |
| legjobb (#2) | y30_psi90 | 238 | 67.8 | 139 | 8.94 | 8.07 | 13.9 |
| legjobb (#2) | y30_psi150 | 846 | 196 | 560 | 10.3 | 16.2 | 63.1 |

## Melyik paraméter számít (a GP hosszskálái, egységkockában: kicsi = érzékeny)

| q_pos | q_psi | q_v | q_omega |
|---|---|---|---|
| 0.65 | 1.21 | 0.96 | 0.98 |

A legjobb súlyok az eval_tracking.py-nak:

```
--mpc_Q 10274.7 10274.7 1489.69 26.5071 26.5071 0.40873 --mpc_R 400 --mpc_S 0
```

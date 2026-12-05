# Az NMPC-arányú RL és az NMPC pontossága és nyomatéka

`logs/runs/eval_matched_accuracy.sh`, `tools/report_matched_accuracy.py`: a 2. végső kiértékelés protokollja (a pályán indulva, megfigyelési zajjal, fix irány), 0.10 és 0.12 m/s, öt pálya; az RL a `torque_matched_seed0` (a jutalom helyi súlyarányai az NMPC Q/R-jéé), az NMPC futásai a végső kiértékelésből. A pozícióhiba a referenciasebesség irányában felbontva: pálya menti (lag, + = lemarad) és merőleges (deviation, + = balra); a sarkok utáni 1 s és az álló referencia nélkül.

## 0.10 m/s

| pálya | szabályzó | pozíció RMSE [mm] | lag RMSE [mm] | lag átlag [mm] | lag max [mm] | deviation RMSE [mm] | deviation átlag [mm] | deviation max [mm] | irány RMSE [°] |
|---|---|---|---|---|---|---|---|---|---|
| circle | NMPC | 3.18 | 3.03 | 2.83 | 5.12 | 0.96 | 0.09 | 4.10 | 0.092 |
| circle | RL (NMPC-súlyarányok) | 10.76 | 9.03 | -5.21 | 17.99 | 5.85 | -0.82 | 10.14 | 0.297 |
| figure eight | NMPC | 3.22 | 3.09 | 2.88 | 5.26 | 0.89 | 0.03 | 3.61 | 0.086 |
| figure eight | RL (NMPC-súlyarányok) | 10.54 | 8.60 | -5.20 | 18.47 | 6.08 | -0.70 | 11.00 | 0.291 |
| sharp square | NMPC | 3.25 | 3.19 | 2.92 | 5.53 | 0.60 | 0.05 | 2.00 | 0.076 |
| sharp square | RL (NMPC-súlyarányok) | 11.09 | 9.31 | -5.61 | 22.86 | 6.02 | -0.46 | 17.09 | 0.286 |
| straight + turn | NMPC | 2.48 | 2.37 | 2.19 | 3.92 | 0.71 | 0.24 | 1.91 | 0.065 |
| straight + turn | RL (NMPC-súlyarányok) | 8.71 | 8.43 | -3.26 | 17.87 | 2.19 | 1.89 | 9.64 | 0.162 |
| rose | NMPC | 3.10 | 2.95 | 2.74 | 5.16 | 0.94 | 0.19 | 2.83 | 0.082 |
| rose | RL (NMPC-súlyarányok) | 10.91 | 9.09 | -5.64 | 20.73 | 6.03 | -0.70 | 10.45 | 0.318 |
| **átlag (5 pálya)** | NMPC | 3.04 | 2.93 | 2.71 | 5.53 | 0.82 | 0.12 | 4.10 | 0.080 |
| **átlag (5 pálya)** | RL (NMPC-súlyarányok) | 10.40 | 8.89 | -4.98 | 22.86 | 5.23 | -0.16 | 17.09 | 0.271 |

## 0.12 m/s

| pálya | szabályzó | pozíció RMSE [mm] | lag RMSE [mm] | lag átlag [mm] | lag max [mm] | deviation RMSE [mm] | deviation átlag [mm] | deviation max [mm] | irány RMSE [°] |
|---|---|---|---|---|---|---|---|---|---|
| circle | NMPC | 3.63 | 3.47 | 3.25 | 5.77 | 1.05 | 0.14 | 3.49 | 0.088 |
| circle | RL (NMPC-súlyarányok) | 11.24 | 9.80 | -6.39 | 18.14 | 5.51 | -1.15 | 10.69 | 0.263 |
| figure eight | NMPC | 3.76 | 3.62 | 3.38 | 5.93 | 1.01 | 0.06 | 3.36 | 0.090 |
| figure eight | RL (NMPC-súlyarányok) | 11.10 | 9.55 | -6.61 | 18.20 | 5.66 | -1.13 | 10.47 | 0.238 |
| sharp square | NMPC | 3.76 | 3.70 | 3.41 | 6.42 | 0.62 | 0.02 | 1.97 | 0.074 |
| sharp square | RL (NMPC-súlyarányok) | 11.58 | 9.99 | -6.88 | 24.62 | 5.86 | -0.92 | 16.92 | 0.248 |
| straight + turn | NMPC | 2.83 | 2.72 | 2.53 | 4.74 | 0.79 | 0.29 | 1.72 | 0.069 |
| straight + turn | RL (NMPC-súlyarányok) | 9.09 | 8.88 | -4.52 | 20.06 | 1.95 | 1.17 | 11.28 | 0.132 |
| rose | NMPC | 3.76 | 3.54 | 3.32 | 6.05 | 1.25 | 0.43 | 3.37 | 0.088 |
| rose | RL (NMPC-súlyarányok) | 11.55 | 9.99 | -7.08 | 23.98 | 5.79 | -1.08 | 11.84 | 0.284 |
| **átlag (5 pálya)** | NMPC | 3.55 | 3.41 | 3.18 | 6.42 | 0.95 | 0.19 | 3.49 | 0.082 |
| **átlag (5 pálya)** | RL (NMPC-súlyarányok) | 10.91 | 9.64 | -6.30 | 24.62 | 4.95 | -0.62 | 16.92 | 0.233 |

## Nyomaték (a négy kerék abszolút nyomatéka, az öt pálya mintái együtt)

| sebesség | szabályzó | medián [mNm] | 95. pc [mNm] | 99. pc [mNm] | max [mNm] | motorgörbe korlátoz [% lépés] | kerék > 8.06 rad/s [% lépés] |
|---|---|---|---|---|---|---|---|
| 0.10 m/s | NMPC | 5.0 | 13.2 | 17.3 | 77.4 | 0.0 | 0.0 |
| 0.10 m/s | RL (NMPC-súlyarányok) | 11.1 | 108.6 | 184.2 | 230.4 | 26.2 | 26.5 |
| 0.12 m/s | NMPC | 5.6 | 14.3 | 18.1 | 97.2 | 0.1 | 0.0 |
| 0.12 m/s | RL (NMPC-súlyarányok) | 10.1 | 97.2 | 179.1 | 234.7 | 24.0 | 23.8 |

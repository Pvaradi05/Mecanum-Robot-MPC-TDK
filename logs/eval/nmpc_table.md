### test_fixed: LTV-MPC és NMPC, Q_BO és Q_BRYSON súlyokkal (2026-10-30)

Az NMPC (`--controller nmpc`, `mpc/nmpc.py` = Mecanum-Robot-MPC-TDK @ 12a2e8a) az LTV-MPC problémáját oldja meg a
nemlineáris modellel (acados SQP); minden más (állapot, mérés, modell, költség, DARE-végsúly, nyomatékdoboz, T, N) közös.
A 2×2 a súlyok és a szabályozó hatását választja szét. Kezdeti hiba nincs, névleges növény, in-process (`--mpc_workers 0`).

| pálya | irányító | súlyok | pozíció RMS / max [mm] | keresztirányú max [mm] | ψ max [°] | sebesség RMS [mm/s] | Δu max [Nm/lépés] | lépésidő átlag [ms] | korlátnál megállt lépések | elveszett |
|---|---|---|---|---|---|---|---|---|---|---|
| circle | LTV-MPC | Q_BO | 0.46 / 0.91 | 0.45 | 0.17 | 6.15 | 0.0488 | 9.80 | – | 0 |
| circle | NMPC | Q_BO | 0.46 / 0.85 | 0.44 | 0.18 | 5.85 | 0.0456 | 4.67 | 60 | 0 |
| circle | LTV-MPC | Q_BRYSON | 4.10 / 5.72 | 2.51 | 0.38 | 4.10 | 0.0101 | 7.11 | – | 0 |
| circle | NMPC | Q_BRYSON | 4.11 / 5.76 | 2.29 | 0.44 | 3.99 | 0.0095 | 4.16 | 18 | 0 |
| ellipse | LTV-MPC | Q_BO | 0.40 / 0.78 | 0.39 | 0.15 | 5.86 | 0.0491 | 9.82 | – | 0 |
| ellipse | NMPC | Q_BO | 0.40 / 0.79 | 0.46 | 0.18 | 6.51 | 0.0390 | 3.56 | 76 | 0 |
| ellipse | LTV-MPC | Q_BRYSON | 3.55 / 5.54 | 2.65 | 0.60 | 3.60 | 0.0098 | 7.15 | – | 0 |
| ellipse | NMPC | Q_BRYSON | 3.54 / 5.55 | 2.71 | 0.57 | 3.70 | 0.0098 | 3.51 | 26 | 0 |
| figure8 | LTV-MPC | Q_BO | 0.47 / 0.81 | 0.46 | 0.14 | 6.39 | 0.0546 | 11.50 | – | 0 |
| figure8 | NMPC | Q_BO | 0.47 / 0.80 | 0.46 | 0.17 | 6.66 | 0.0481 | 4.30 | 58 | 0 |
| figure8 | LTV-MPC | Q_BRYSON | 4.25 / 5.97 | 3.25 | 0.77 | 4.32 | 0.0105 | 7.12 | – | 0 |
| figure8 | NMPC | Q_BRYSON | 4.22 / 5.82 | 2.87 | 0.68 | 3.96 | 0.0096 | 3.50 | 20 | 0 |
| square | LTV-MPC | Q_BO | 0.48 / 0.88 | 0.43 | 0.14 | 6.70 | 0.0603 | 9.81 | – | 0 |
| square | NMPC | Q_BO | 0.48 / 0.83 | 0.42 | 0.16 | 5.97 | 0.0581 | 3.94 | 62 | 0 |
| square | LTV-MPC | Q_BRYSON | 4.24 / 5.90 | 2.73 | 0.38 | 4.35 | 0.0105 | 6.42 | – | 0 |
| square | NMPC | Q_BRYSON | 4.27 / 5.93 | 2.62 | 0.37 | 4.42 | 0.0113 | 2.77 | 44 | 0 |

- **Azonos súlyokkal a két szabályozó gyakorlatilag egyforma** (a pozíció RMS 0.01 mm-en belül): néhány mm-es hibánál
  a referencia menti linearizálás pontos, az NMPC első SQP-iterációja (= az LTV-MPC lépése) már majdnem a megoldás.
  A különbséget a súlyok adják: a Q_BO ~9× kisebb pozícióhibát ad, ~5× durvább nyomatékkal (Δu max).
- **Q_BO az NMPC-vel sem divergál** Isaac-ben (a társ Gazebo-ban látta divergálni mindkét szabályozóval).
- **Lépésidő:** az NMPC lépése gyorsabb (acados C-kód; az LTV-MPC Python-kondenzálás + quadprog). Az acados-megoldás
  átlag 0.5–0.6 ms, ~3.6 SQP-iteráció. Korlátnál megállt lépés (`status` 3): Q_BRYSON 1.6–3.7 %, Q_BO 5–7 %,
  a KKT-maradék ott ~10⁻⁶–10⁻⁵ (a 10-iterációs korlát); egyszer a 40 ms-os időkorlát is (Q_BO, square, t = 42.45 s,
  2 iteráció után, 26-os gépterhelésnél).
- **`--mpc_workers` nem bitre azonos az NMPC-nél:** a workerek egyszálú BLAS-sal számolnak, a 10⁻¹⁵-ös kerekítés ott,
  ahol a KKT éppen a 10⁻⁶-os tolerancián van, más iterációszámot ad (ellipse: max 0.47 mm eltérés). Egy összevetésen
  belül minden futás ugyanazzal a `--mpc_workers` beállítással menjen. Az LTV-MPC a módosítás előttivel bitre azonos.

Parancsok (`R` = refs, `PY` mint a README-ben): `eval_tracking.py --controller {mpc,nmpc} [--mpc_Q 40000 40000 3283 2500 2500 100 |
1e7 1e7 1e6 17.5888 17.5888 15.22] --traj_dir $R/test_fixed --headless`; táblázat: `tools/metrics.py --table`.

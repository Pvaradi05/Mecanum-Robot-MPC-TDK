# Step 6: computation time (accuracy 0.10 m/s, ten paths, one run at a time, nothing else on the machine)

Hardware and software: see hardware.txt. --mpc_workers 0 (the evaluation's setting): the ten robots' controllers are stepped one after another in the Isaac process; compute_ms is one robot's step.

| controller | steps | compute_ms mean / median / p95 / p99 / max | margin to 50 ms at p99 / max | steps > 50 ms | QP / SQP time mean / p99 / max [ms] | budget hits (40 ms) | iteration-cap hits (10) | mean SQP iterations |
|---|---|---|---|---|---|---|---|---|
| LTV-MPC | 7275 | 3.96 / 3.88 / 5.60 / 6.11 / 7.72 | 43.9 / 42.3 | 0 | 0.053 / 0.074 / 2.162 |  |  | – |
| NMPC | 7275 | 1.60 / 1.52 / 2.33 / 2.47 / 2.68 | 47.5 / 47.3 | 0 | 0.268 / 0.448 / 0.491 | 0 | 0 | 3.00 |
| OF-NMPC | 7275 | 1.87 / 1.80 / 2.71 / 2.89 / 3.30 | 47.1 / 46.7 | 0 | 0.272 / 0.455 / 0.880 | 0 | 0 | 3.00 |
| RL | 7275 | 0.05 / 0.05 / 0.08 / 0.09 / 1.83 | 49.9 / 48.2 | 0 | – |  |  | – |

SQP iterations per step (NMPC, OF-NMPC):

| iterations | 0 | 1 | 2 | 3 | 4 | 5 | 6 | 7 | 8 | 9 | 10 |
|---|---|---|---|---|---|---|---|---|---|---|---|
| NMPC | 0 | 0 | 0 | 7275 | 0 | 0 | 0 | 0 | 0 | 0 | 0 |
| OF-NMPC | 0 | 0 | 0 | 7275 | 0 | 0 | 0 | 0 | 0 | 0 | 0 |

Identical-output check of the default path (timing run vs the TDK accuracy lane, OF-NMPC vs its Step 1 lane; every column except compute_ms, qp_ms): max |diff| = LTV-MPC 0, NMPC 0, OF-NMPC 0, RL 0.

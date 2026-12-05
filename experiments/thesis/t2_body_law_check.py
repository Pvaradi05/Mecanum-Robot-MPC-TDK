"""Follow-up 2a: does the body-frame anisotropic law (D15) superpose? Predict the body-frame resistance of every steady
Task 2 configuration from the per-axis laws fitted on forward (xi), lateral (eta) and rotation (psi) motion,

    w_rr,i = a_i m_s g sgn(nu_i) + b_i m_s g nu_i,     i = xi, eta, psi        (sgn smoothed: tanh(nu_i / eps_i))

with the measured steady body velocity nu, and compare with the measured W^T u_ss. The diagonal runs are the real test
(nu_xi = nu_eta = v/sqrt2: superposition of the xi and eta laws); the per-wheel law (d) is evaluated on the same runs for
comparison. Output: results/thesis/02_rolling_resistance/body_law_check.json (+ printed table).

    python experiments/thesis/t2_body_law_check.py
"""
import csv
import json
import os
import sys

import numpy as np

sys.path.insert(0, os.path.dirname(__file__))
import common  # noqa: E402
import model_rr  # noqa: E402
from mpc import params  # noqa: E402

G = 9.81
OUT = os.path.join(common.RESULTS, "02_rolling_resistance")


def main():
    p = params.from_urdf(common.URDF)
    fit_path = os.path.join(OUT, "fit_coefficients.json")
    bf = model_rr.body_law_from_fit(fit_path, p)
    wheel_law = model_rr.law_from_fit(fit_path, p)
    rows = list(csv.DictReader(open(os.path.join(OUT, "table_resistance_grid.csv"))))
    res = {}
    for mot in ("forward", "lateral", "diagonal", "rotation"):
        sel = [r for r in rows if r["group"] == "mass" and r["motion"] == mot and r["steady"] == "True"]
        meas, pred_b, pred_w = [], [], []
        for r in sel:
            nu = np.array([float(r["nu_xi"]), float(r["nu_eta"]), float(r["nu_psidot"])])
            mg = float(r["m_s_kg"]) * G
            pred_b.append(model_rr.body_resistance(nu[None], bf, mg)[0])
            w4 = np.array([float(r[f"w{j}_mean_rad_s"]) for j in range(1, 5)])
            law = dict(wheel_law, N=mg / 4.0)
            pred_w.append(p.G @ model_rr.tau_rr(w4[None], p, law)[0])
            meas.append(np.array([float(r["F_xi_N"]), float(r["F_eta_N"]), float(r["tau_Nm"])]))
        meas, pred_b, pred_w = map(np.array, (meas, pred_b, pred_w))
        comp = {"forward": [0], "lateral": [1], "diagonal": [0, 1], "rotation": [2]}[mot]
        out = {"n": len(sel), "components": [["F_xi", "F_eta", "tau"][c] for c in comp]}
        for name, pr in (("body_frame_law", pred_b), ("per_wheel_law_d", pred_w)):
            mm, pp = meas[:, comp].ravel(), pr[:, comp].ravel()
            out[name] = {"scale_measured_over_predicted": float(np.sum(mm * pp) / np.sum(pp * pp)),
                         "R2": float(1 - np.sum((mm - pp) ** 2) / np.sum((mm - mm.mean()) ** 2)),
                         "rmse": float(np.sqrt(np.mean((mm - pp) ** 2))),
                         "mean_rel_error": float(np.mean((pp - mm) / mm))}
        if mot == "diagonal":   # per component at 0.10 m/s, nominal mass
            nom = [i for i, r in enumerate(sel) if float(r["mass_scale"]) == 1.0 and abs(float(r["v_m_s"]) - 0.1) < 1e-9]
            out["nominal_0p10"] = {"measured_F_xi_F_eta_N": np.abs(meas[nom][:, :2]).mean(0).tolist(),
                                   "body_law_F_xi_F_eta_N": np.abs(pred_b[nom][:, :2]).mean(0).tolist(),
                                   "per_wheel_law_F_xi_F_eta_N": np.abs(pred_w[nom][:, :2]).mean(0).tolist()}
        res[mot] = out
    summary = {"body_law": bf, "eps": {"xi_eta_m_s": bf["eps"][0], "psi_rad_s": bf["eps"][2]}, "check": res}
    with open(os.path.join(OUT, "body_law_check.json"), "w") as f:
        json.dump(summary, f, indent=2)
    for mot, o in res.items():
        b, w = o["body_frame_law"], o["per_wheel_law_d"]
        print(f"{mot:9s} n={o['n']:3d}  body law: scale {b['scale_measured_over_predicted']:.3f} R2 {b['R2']:.3f} "
              f"mean rel err {b['mean_rel_error'] * 100:+.1f} %   | per-wheel (d): scale "
              f"{w['scale_measured_over_predicted']:.3f} R2 {w['R2']:.3f} mean rel err {w['mean_rel_error'] * 100:+.1f} %")
    print("diagonal nominal 0.10:", res["diagonal"]["nominal_0p10"])


if __name__ == "__main__":
    main()

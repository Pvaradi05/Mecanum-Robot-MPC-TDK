"""Model parameter table of thesis Sec. 4.4 (handoff Task 0, item 4), from the URDF the controllers read
(mpc/params.from_urdf), plus the derived constants of eq. 4.11 and the cross-checks:

* J0 (body about the vertical through C) and J2 (one wheel incl. its rollers about the vertical through the wheel centre)
  are not stored by params.py; they are computed here from the same URDF and checked against the code's J_C through
  J_C = J0 + 4 (J2 + m1 (rho^2 + l^2))  (eq. 4.7);
* m_e, J_e (eq. 4.12) against the code's properties;
* the wheel accelerations of eq. 4.10 (k2, A2, C2) against the code's body-frame model (mpc/wheel_dynamics.f) on random
  states and inputs.

    python experiments/thesis/facts_parameters.py   -> results/thesis/00_facts/model_parameters.{csv,json}
"""
import csv
import os
import sys
import xml.etree.ElementTree as ET

import numpy as np

sys.path.insert(0, os.path.dirname(__file__))
import common  # noqa: E402
from mpc import motor, params, wheel_dynamics  # noqa: E402

G = 9.81


def urdf_inertias(path, p):
    """(m0, m1, J0, J2, CoM of the body in base_link) from the URDF; J0 about the vertical through C = base_link origin
    (as params.py uses it), J2 per wheel about the vertical through its centre, averaged over the wheels."""
    root = ET.parse(path).getroot()
    links = {lk.get("name"): lk for lk in root.findall("link")}
    joints = {j.find("child").get("link"): j for j in root.findall("joint")}

    def origin(el):
        o = el.find("origin") if el is not None else None
        if o is None:
            return np.zeros(3), np.eye(3)
        return np.array([float(v) for v in o.get("xyz", "0 0 0").split()]), params._rpy(
            [float(v) for v in o.get("rpy", "0 0 0").split()])

    def pose(link):
        if link == "base_link":
            return np.zeros(3), np.eye(3)
        j = joints[link]
        pt, pR = pose(j.find("parent").get("link"))
        t, R = origin(j)
        return pt + pR @ t, pR @ R

    def inertial(link):
        el = links[link].find("inertial")
        m = float(el.find("mass").get("value"))
        a = el.find("inertia").attrib
        I = np.array([[float(a["ixx"]), float(a.get("ixy", 0)), float(a.get("ixz", 0))],
                      [float(a.get("ixy", 0)), float(a["iyy"]), float(a.get("iyz", 0))],
                      [float(a.get("ixz", 0)), float(a.get("iyz", 0)), float(a["izz"])]])
        lt, lR = pose(link)
        ct, cR = origin(el)
        Rw = lR @ cR
        return m, lt + lR @ ct, Rw @ I @ Rw.T

    m0, c0, I0 = inertial("base_link")
    J0 = I0[2, 2] + m0 * (c0[0] ** 2 + c0[1] ** 2)
    m1s, J2s = [], []
    for w in params.WHEELS:
        wt, _ = pose(f"{w}_wheel")
        m1, J2 = 0.0, 0.0
        for name in [f"{w}_wheel"] + [n for n in links if n.startswith(f"{w}_roller_")]:
            m, c, I = inertial(name)
            d = c - wt
            m1 += m
            J2 += I[2, 2] + m * (d[0] ** 2 + d[1] ** 2)
        m1s.append(m1)
        J2s.append(J2)
    return m0, float(np.mean(m1s)), J0, float(np.mean(J2s)), c0


def main():
    p = params.from_urdf(common.URDF)
    m0, m1, J0, J2, c0 = urdf_inertias(common.URDF, p)
    R, rho, l, L, ms, JC, J1 = p.R, p.rho, p.l, p.L, p.m_s, p.J_C, p.J1
    A = ms * R ** 2 / 8 + JC * R ** 2 / (16 * L ** 2) + J1
    B = JC * R ** 2 / (16 * L ** 2)
    C = ms * R ** 2 / 8 - JC * R ** 2 / (16 * L ** 2)
    k2 = R * (B + C) / (2 * L * (A + C))
    A2 = (3 * A + 4 * B - C) / (4 * (A + C) * (A + 2 * B - C))
    C2 = (A + 4 * B - 3 * C) / (4 * (A + C) * (A + 2 * B - C))
    me, Je = ms + 4 * J1 / R ** 2, JC + 4 * J1 * L ** 2 / R ** 2

    # cross-checks (rule 3: < 1e-9)
    checks = {
        "J_C: eq. 4.7 from J0, J2, m1 vs params.J_C": abs(J0 + 4 * (J2 + m1 * (rho ** 2 + l ** 2)) - JC),
        "m_s: m0 + 4 m1 vs params.m_s": abs(m0 + 4 * m1 - ms),
        "m_e: eq. 4.12 vs params.m_e": abs(me - p.m_e),
        "J_e: eq. 4.12 vs params.J_e": abs(Je - p.J_e),
    }
    h = (A2 - C2) / 2
    rng = np.random.default_rng(0)
    dmax = 0.0
    for _ in range(10000):
        z = np.r_[rng.normal(size=3), rng.uniform(-8.06, 8.06, 3)]
        u = rng.uniform(-1.95, 1.95, 4)
        w1, w2, w3 = z[3:]
        u1, u2, u3, u4 = u
        d = w2 - w3
        acc = np.array([k2 * (w2 + w3) * d + A2 * u1 - h * (u2 - u3) + C2 * u4,
                        k2 * (w3 - 2 * w1 - w2) * d + A2 * u2 - h * (u1 - u4) + C2 * u3,
                        k2 * (w3 - 2 * w1 - w2) * d + A2 * u3 + h * (u1 - u4) + C2 * u2])
        code = wheel_dynamics.f(z, u, p)[3:]
        dmax = max(dmax, float(np.abs(acc - code).max() / max(1.0, np.abs(acc).max())))
    checks["eq. 4.10 vs wheel_dynamics.f, max relative difference of the wheel accelerations (10^4 random)"] = dmax

    W = p.W
    rows = [
        ("R", "wheel (roller envelope) radius", R, "m", "CAD (60.6 mm wheel), URDF collision-sphere envelope"),
        ("rho", "longitudinal distance of the axles from C", rho, "m", "CAD (URDF joint origin)"),
        ("l", "lateral distance of the wheel centres from C", l, "m", "CAD (URDF joint origin)"),
        ("rho+l", "lever arm", L, "m", "derived"),
        ("delta", "roller angle", 45.0, "deg", "CAD (roller generator)"),
        ("m0", "mass of the body", m0, "kg", "measured (weighed)"),
        ("m1", "mass of one wheel incl. 9 rollers", m1, "kg", "measured (weighed); split hub/rollers from CAD"),
        ("m_s", "total mass m0 + 4 m1", ms, "kg", "derived"),
        ("J0", "body about the vertical through C", J0, "kg m^2", "CAD (homogeneous density) at the weighed mass"),
        ("J1", "one wheel incl. rollers about its axle", J1, "kg m^2", "CAD"),
        ("J2", "one wheel incl. rollers about the vertical through its centre", J2, "kg m^2", "CAD"),
        ("J_C", "robot about the vertical through C, J0 + 4 (J2 + m1 (rho^2 + l^2))", JC, "kg m^2", "derived"),
        ("m_e", "m_s + 4 J1 / R^2", me, "kg", "derived (eq. 4.12)"),
        ("J_e", "J_C + 4 J1 (rho+l)^2 / R^2", Je, "kg m^2", "derived (eq. 4.12)"),
        ("A", "eq. 4.11", A, "kg m^2", "derived"),
        ("B", "eq. 4.11", B, "kg m^2", "derived"),
        ("C", "eq. 4.11", C, "kg m^2", "derived"),
        ("A2", "eq. 4.11", A2, "1/(kg m^2)", "derived"),
        ("C2", "eq. 4.11", C2, "1/(kg m^2)", "derived"),
        ("k2", "eq. 4.11", k2, "1 (dimensionless)", "derived"),
        ("u_max", "wheel torque bound", motor.U_MAX, "N m", "datasheet (XM430-W210-T, 12 V performance graph)"),
        ("omega_max", "wheel speed limit (no-load speed)", motor.OMEGA_MAX, "rad/s", "datasheet (77 rev/min at 12 V)"),
        ("N_i", "nominal normal load per wheel m_s g / 4", ms * G / 4, "N", "derived (g = 9.81 m/s^2)"),
    ]
    out = os.path.join(common.RESULTS, "00_facts")
    os.makedirs(out, exist_ok=True)
    with open(os.path.join(out, "model_parameters.csv"), "w", newline="") as f:
        wr = csv.writer(f)
        wr.writerow(["symbol", "description", "value", "unit", "origin"])
        for r in rows:
            wr.writerow([r[0], r[1], f"{r[2]:.6g}", r[3], r[4]])
    common.write_json(os.path.join(out, "model_parameters.json"), {
        "parameters": {r[0]: {"value": r[2], "unit": r[3], "origin": r[4], "description": r[1]} for r in rows},
        "W": W, "body_com_in_base_link_m": c0, "checks_abs_or_rel_diff": checks, "urdf": common.URDF,
        "git": common.git_info()})
    for r in rows:
        print(f"{r[0]:10s} {r[2]:14.6g} {r[3]:18s} {r[4]}")
    print("W =\n", np.round(W * R, 6), "/ R")
    print("body CoM in base_link [m]:", c0)
    for k, v in checks.items():
        print(f"check {k}: {v:.3e}")


if __name__ == "__main__":
    main()

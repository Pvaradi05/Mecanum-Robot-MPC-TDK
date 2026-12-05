"""Task 2 (thesis Sec. 4.8): steady torque needed to hold a constant velocity. Run part (Isaac Lab).

One env per configuration (D3), all in one process:
  motion forward / lateral / diagonal / rotation, both directions; v in --speeds (rotation: psi_dot = v/(rho+l));
  body-mass scale in --mass_scales (roller friction nominal 0.9); at mass scale 1.0 also roller friction in --frictions.
Instrument: instruments.BodyVelocityPI (D1): w = Kp e + Ki int e on the measured body velocity nu, u = W (W^T W)^-1 w,
clip +-u_max, 50 ms ZOH. nu_des is ramped linearly over --ramp s and held for --hold s.
Logged every 50 ms: the commanded torque (held over the period), and the period means (all 18 physics steps) of the body
velocity, the actual wheel joint velocities and the applied torques.

Ablation (--ablation): the same instrument at nominal mass, v = 0.10 m/s, forward (both directions) and the other motions,
with contact damping x --contact_damping_scale or roller-joint damping --roller_damping (config override in memory).

    python experiments/thesis/t2_rolling_resistance.py --headless                       # the grid
    python experiments/thesis/t2_rolling_resistance.py --headless --ablation --contact_damping_scale 0.5 --tag cd050
    python experiments/thesis/t2_analyze.py --grid <run> [--ablation <run> ...]
"""
import argparse
import os
import sys

import numpy as np

sys.path.insert(0, os.path.dirname(__file__))
import common  # noqa: E402
import isaac_env  # noqa: E402

MOTIONS = ("forward", "lateral", "diagonal", "rotation")


def nu_command(motion, v, L):
    return {"forward": (v, 0.0, 0.0), "lateral": (0.0, v, 0.0), "diagonal": (v / np.sqrt(2), v / np.sqrt(2), 0.0),
            "rotation": (0.0, 0.0, v / L)}[motion]


def build_cases(args):
    cases = []
    if args.ablation:
        for m in args.motions:
            for d in (+1, -1):
                cases.append(dict(motion=m, direction=d, v=0.10, mass_scale=1.0, friction=None, group="ablation"))
        return cases
    for s in args.mass_scales:
        for v in args.speeds:
            for m in args.motions:
                for d in (+1, -1):
                    cases.append(dict(motion=m, direction=d, v=v, mass_scale=s, friction=None, group="mass"))
    for mu in args.frictions:
        for v in args.speeds:
            for m in args.motions:
                for d in (+1, -1):
                    cases.append(dict(motion=m, direction=d, v=v, mass_scale=1.0, friction=mu, group="friction"))
    return cases


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--speeds", type=float, nargs="+", default=[0.02, 0.04, 0.06, 0.08, 0.10, 0.12])
    ap.add_argument("--mass_scales", type=float, nargs="+", default=[0.6, 0.8, 1.0, 1.2, 1.4])
    ap.add_argument("--frictions", type=float, nargs="+", default=[0.3, 0.7, 1.1])
    ap.add_argument("--motions", nargs="+", default=list(MOTIONS), choices=MOTIONS)
    ap.add_argument("--ramp", type=float, default=1.0)
    ap.add_argument("--hold", type=float, default=10.0)
    ap.add_argument("--settle", type=float, default=0.5)
    ap.add_argument("--ablation", action="store_true")
    ap.add_argument("--contact_damping_scale", type=float, default=None)
    ap.add_argument("--roller_damping", type=float, default=None)
    ap.add_argument("--seed", type=int, default=0)
    ap.add_argument("--tag", default=None)
    isaac_env.add_args(ap)
    args = ap.parse_args()
    app = isaac_env.launch(args)

    from mpc import motor, params
    import instruments

    p = params.from_urdf(common.URDF)
    # wheel-speed limit check (handoff: "check the wheel-speed limit first")
    vmax = max(args.speeds) if not args.ablation else 0.10
    wmax = max(np.abs(p.W @ np.array(nu_command(m, vmax, p.L))).max() for m in MOTIONS)
    if wmax > motor.OMEGA_MAX:
        raise SystemExit(f"wheel speed {wmax:.2f} rad/s > omega_max {motor.OMEGA_MAX:.2f} rad/s")
    print(f"[t2] largest commanded wheel speed {wmax:.2f} rad/s (limit {motor.OMEGA_MAX:.2f})", flush=True)

    overrides = {}
    if args.contact_damping_scale is not None:
        overrides["contact_damping_scale"] = args.contact_damping_scale
    if args.roller_damping is not None:
        overrides["roller_damping"] = args.roller_damping
    cases = build_cases(args)
    n = len(cases)
    out = common.run_dir("02_rolling_resistance", args.tag or ("ablation" if args.ablation else "grid"))
    sim = isaac_env.Sim(args, n, overrides=overrides, seed=args.seed)
    for s in sorted({c["mass_scale"] for c in cases}):
        if s != 1.0:
            sim.set_mass_scale([i for i, c in enumerate(cases) if c["mass_scale"] == s], s)
    for mu in sorted({c["friction"] for c in cases if c["friction"] is not None}):
        sim.set_friction([i for i, c in enumerate(cases) if c["friction"] == mu], mu)
    sim.settle(args.settle)
    nu_cmd = np.array([np.array(nu_command(c["motion"], c["v"], p.L)) * c["direction"] for c in cases])
    pi = instruments.BodyVelocityPI(p, sim.T, n, sim.u_max)

    n_per = int(np.ceil((args.ramp + args.hold) / sim.T))
    L = {k: np.zeros((n, n_per, 4 if k in ("u_cmd", "w", "tau") else 3)) for k in ("u_cmd", "w", "tau", "nu", "pose")}
    nu_des_log = np.zeros((n, n_per, 3))
    z_mean = np.zeros((n, n_per))
    for k in range(n_per):
        t = k * sim.T
        s = sim.state()
        r = min(t / args.ramp, 1.0) if args.ramp > 0 else 1.0
        nu_des = r * nu_cmd
        u = pi(nu_des, s["nu"])
        sim.set_torque(u)
        L["pose"][:, k] = s["pose"]
        acc = {"w": 0.0, "tau": 0.0, "nu": 0.0, "z": 0.0}
        for _ in range(sim.decimation):
            sim.physics_step()
            s2 = sim.state()
            for key in acc:
                acc[key] = acc[key] + s2[key]
        L["u_cmd"][:, k] = s2["u_cmd"]
        for key in ("w", "tau", "nu"):
            L[key][:, k] = acc[key] / sim.decimation
        z_mean[:, k] = acc["z"] / sim.decimation
        nu_des_log[:, k] = nu_des
        if k % 40 == 0:
            print(f"[t2] t = {t:5.2f} s", flush=True)
    data = dict(L)
    data.update(t=np.arange(n_per) * sim.T, nu_des=nu_des_log, nu_cmd=nu_cmd, z=z_mean,
                motion=np.array([c["motion"] for c in cases]), direction=np.array([c["direction"] for c in cases]),
                speed=np.array([c["v"] for c in cases]), mass_scale=np.array([c["mass_scale"] for c in cases]),
                friction=np.array([np.nan if c["friction"] is None else c["friction"] for c in cases]),
                group=np.array([c["group"] for c in cases]), body_mass=sim.body_masses(),
                friction_sim=sim.frictions()[0], friction_sim_dyn=sim.frictions()[1], T=sim.T, ramp=args.ramp,
                hold=args.hold, kp=pi.kp, ki=pi.ki)
    np.savez_compressed(os.path.join(out, "raw.npz"), **data)
    common.write_json(os.path.join(out, "meta.json"), common.run_metadata({
        "task": "02_rolling_resistance", "n_envs": n, "device": args.device, "overrides": overrides,
        "instrument": {"type": "body-velocity PI, u = W (W^T W)^-1 w, 50 ms ZOH", "kp": pi.kp, "ki": pi.ki,
                       "tau_s": instruments.TAU}, "cases": cases}))
    print(f"[t2] {n} configurations -> {out}", flush=True)
    sim.close()
    app.close()


if __name__ == "__main__":
    main()

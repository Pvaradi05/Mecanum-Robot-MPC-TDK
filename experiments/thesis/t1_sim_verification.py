"""Task 1 (thesis Sec. 3.5): simulator verification with the elementary Mecanum motions. Run part (Isaac Lab).

Every env drives one elementary motion with the per-wheel speed PI (instruments.WheelSpeedPI, D1): the commanded wheel
speeds are phi_dot_ref = W nu_cmd, ramped linearly from 0 over --ramp s, then held for --hold s. Motions (handoff
Sec. 3): forward nu = (v, 0, 0), lateral (0, v, 0), diagonal (v/sqrt2, v/sqrt2, 0), rotation (0, 0, v/(rho+l)); both
directions; v in --speeds. Nominal mass and friction. Logged at every physics step (360 Hz): pose, world velocity, body
velocity nu, base height, actual wheel joint velocities, applied and commanded torques.

    python experiments/thesis/t1_sim_verification.py --headless          # -> results/thesis/01_sim_verification/runs/<id>/raw.npz
    python experiments/thesis/t1_analyze.py --run <that folder>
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


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--speeds", type=float, nargs="+", default=[0.05, 0.10])
    ap.add_argument("--motions", nargs="+", default=list(MOTIONS), choices=MOTIONS)
    ap.add_argument("--ramp", type=float, default=1.0)
    ap.add_argument("--hold", type=float, default=10.0)
    ap.add_argument("--settle", type=float, default=0.5, help="zero torque before the start [s] (spawn drop)")
    ap.add_argument("--seed", type=int, default=0)
    ap.add_argument("--tag", default=None)
    isaac_env.add_args(ap)
    args = ap.parse_args()
    app = isaac_env.launch(args)

    from mpc import params
    import instruments

    p = params.from_urdf(common.URDF)
    cases = [(m, d, v) for v in args.speeds for m in args.motions for d in (+1, -1)]
    n = len(cases)
    out = common.run_dir("01_sim_verification", args.tag)
    sim = isaac_env.Sim(args, n, seed=args.seed)
    assert abs(sim.T - 0.05) < 1e-12 and sim.decimation == 18, (sim.T, sim.decimation)
    sim.settle(args.settle)
    nu_cmd = np.array([np.array(nu_command(m, v, p.L)) * d for m, d, v in cases])
    w_cmd = nu_cmd @ p.W.T                                 # (n, 4) target wheel speeds after the ramp
    pi = instruments.WheelSpeedPI(p, sim.T, n, sim.u_max)

    n_per = int(np.ceil((args.ramp + args.hold) / sim.T))
    n_phys = n_per * sim.decimation
    keys = ("pose", "vel_w", "nu", "z", "w", "tau", "u_cmd")
    log = {k: [] for k in keys}
    t_log, wref_log = [], []
    for k in range(n_per):
        t = k * sim.T
        s = sim.state()
        r = min(t / args.ramp, 1.0) if args.ramp > 0 else 1.0
        w_ref = r * w_cmd
        sim.set_torque(pi(w_ref, s["w"]))
        for _ in range(sim.decimation):
            sim.physics_step()
            s = sim.state()
            for key in keys:
                log[key].append(s[key])
            t_log.append(sim.t)
            wref_log.append(w_ref)
    data = {k: np.stack(v, 1) for k, v in log.items()}         # (n, n_phys, .)
    data.update(t=np.array(t_log), w_ref=np.stack(wref_log, 1), nu_cmd=nu_cmd, w_cmd=w_cmd,
                motion=np.array([c[0] for c in cases]), direction=np.array([c[1] for c in cases]),
                speed=np.array([c[2] for c in cases]), physics_dt=sim.dt, T=sim.T, decimation=sim.decimation,
                ramp=args.ramp, hold=args.hold, kp=pi.kp, ki=pi.ki, body_mass=sim.body_masses(),
                friction=sim.frictions()[0])
    np.savez_compressed(os.path.join(out, "raw.npz"), **data)
    common.write_json(os.path.join(out, "meta.json"), common.run_metadata({
        "task": "01_sim_verification", "n_envs": n, "device": args.device, "physics_steps": n_phys,
        "instrument": {"type": "per-wheel speed PI, 50 ms ZOH", "kp_Nms_per_rad": pi.kp, "ki_Nm_per_rad": pi.ki,
                       "tau_s": instruments.TAU},
        "cases": [{"motion": m, "direction": d, "v": v} for m, d, v in cases]}))
    print(f"[t1] {n} runs, {n_phys} physics steps -> {out}", flush=True)
    sim.close()
    app.close()


if __name__ == "__main__":
    main()

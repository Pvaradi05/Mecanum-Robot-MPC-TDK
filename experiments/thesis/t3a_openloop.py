"""Task 3a (thesis Sec. 4.7): identical open-loop torque sequences (ZOH over T = 50 ms) on Isaac; the model side is
propagated offline in t3a_analyze.py from the same initial state at rest. Run part (Isaac Lab).

Sequences (one env each):
  ff_circle    the step-averaged reference torques u_ref of refs/test_tangent/circle.csv (tangent heading), first --ff_len s
  ff_figure8   the same for refs/test_tangent/figure8.csv
  multisine    zero-mean multisine in the three body-frame forces w = [F_xi, F_eta, tau], mapped with u = W (W^T W)^-1 w
               (eq. 4.16); cosines (zero-mean velocity response), per axis three frequencies, amplitudes scaled on the
               nominal model so that |v| <= --v_peak and |psi_dot| <= --r_peak (combined translation and rotation: the
               k2 / psi_dot terms are active), --ms_len s.
Logged at every physics step (360 Hz): pose, world and body velocity, actual wheel joint velocities, torques.

    python experiments/thesis/t3a_openloop.py --headless
    python experiments/thesis/t3a_analyze.py --run <folder>
"""
import argparse
import os
import sys

import numpy as np

sys.path.insert(0, os.path.dirname(__file__))
import common  # noqa: E402
import isaac_env  # noqa: E402

MS_FREQS = {0: (0.23, 0.61, 1.07), 1: (0.31, 0.73, 1.19), 2: (0.41, 0.83, 1.31)}
"""Multisine frequencies per body axis (xi, eta, psi) [Hz]: distinct, non-harmonic, inside the controllers' band."""


def ff_sequence(path, T, length):
    ref = common.load_table(path)
    t = ref["t"]
    tk = np.arange(0.0, length, T)
    idx = np.searchsorted(t, tk - 1e-9)                    # rows at t = k T (the tau columns: averages over [kT, kT+T])
    return np.c_[ref["tau_1"][idx], ref["tau_2"][idx], ref["tau_3"][idx], ref["tau_4"][idx]]


def multisine_w(T, length, amp):
    """Body-frame force/moment sequence (K, 3) sampled at the middle of each period (ZOH)."""
    tk = np.arange(0.0, length, T) + T / 2
    w = np.zeros((len(tk), 3))
    for ax, freqs in MS_FREQS.items():
        for f in freqs:
            w[:, ax] += amp[ax] * np.cos(2 * np.pi * f * tk) / len(freqs)
    return w


def scale_multisine(p, T, length, v_peak, r_peak):
    """Amplitudes so that the nominal model's peak |v| / |psi_dot| match v_peak / r_peak (two fixed-point passes)."""
    from mpc import wheel_dynamics

    amp = np.array([1.0, 1.0, 0.05])
    for _ in range(3):
        u = multisine_w(T, length, amp) @ p.G_pinv.T
        z = np.zeros(6)
        vmax = np.zeros(3)
        for uk in u:
            z = wheel_dynamics.rk4_step(z, uk, T, p)
            nu = wheel_dynamics.J3(p) @ z[3:]
            vmax = np.maximum(vmax, np.abs(nu))
        amp = amp * np.array([v_peak / vmax[0], v_peak / vmax[1], r_peak / vmax[2]])
    return amp


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--ff_len", type=float, default=5.0)
    ap.add_argument("--ms_len", type=float, default=10.0)
    ap.add_argument("--v_peak", type=float, default=0.10, help="peak |v_xi|, |v_eta| of the nominal model [m/s]")
    ap.add_argument("--r_peak", type=float, default=0.8, help="peak |psi_dot| of the nominal model [rad/s]")
    ap.add_argument("--settle", type=float, default=0.5)
    ap.add_argument("--tag", default=None)
    isaac_env.add_args(ap)
    args = ap.parse_args()
    app = isaac_env.launch(args)
    from mpc import params

    p = params.from_urdf(common.URDF)
    T = 0.05
    seqs = {"ff_circle": ff_sequence(os.path.join(common.REFS, "test_tangent", "circle.csv"), T, args.ff_len),
            "ff_figure8": ff_sequence(os.path.join(common.REFS, "test_tangent", "figure8.csv"), T, args.ff_len)}
    amp = scale_multisine(p, T, args.ms_len, args.v_peak, args.r_peak)
    seqs["multisine"] = multisine_w(T, args.ms_len, amp) @ p.G_pinv.T
    names = list(seqs)
    K = max(len(s) for s in seqs.values())
    U = np.zeros((len(names), K, 4))
    for i, nm in enumerate(names):
        U[i, :len(seqs[nm])] = seqs[nm]                    # zero torque after the end of a shorter sequence
    lengths = np.array([len(seqs[nm]) for nm in names])

    out = common.run_dir("03_model_validation", args.tag or "openloop")
    sim = isaac_env.Sim(args, len(names))
    sim.settle(args.settle)
    keys = ("pose", "vel_w", "nu", "w", "tau", "u_cmd")
    log = {k: [] for k in keys}
    s50 = {k: [] for k in keys}
    t_log = []
    for k in range(K):
        s = sim.state()
        for key in keys:
            s50[key].append(s[key])
        sim.set_torque(U[:, k])
        for _ in range(sim.decimation):
            sim.physics_step()
            s = sim.state()
            for key in keys:
                log[key].append(s[key])
            t_log.append(sim.t)
    s = sim.state()
    for key in keys:
        s50[key].append(s[key])
    data = {f"phys_{k}": np.stack(v, 1) for k, v in log.items()}
    data.update({f"s50_{k}": np.stack(v, 1) for k, v in s50.items()})
    data.update(t_phys=np.array(t_log), t50=np.arange(K + 1) * T, U=U, lengths=lengths, names=np.array(names),
                ms_amp=amp, ms_freqs=np.array([MS_FREQS[a] for a in range(3)]), T=T, physics_dt=sim.dt)
    np.savez_compressed(os.path.join(out, "raw.npz"), **data)
    common.write_json(os.path.join(out, "meta.json"), common.run_metadata({
        "task": "03_model_validation/openloop", "n_envs": len(names), "sequences": names,
        "multisine_amplitudes_[N,N,Nm]": amp, "multisine_freqs_Hz": MS_FREQS, "v_peak": args.v_peak,
        "r_peak": args.r_peak}))
    print(f"[t3a] {names} -> {out}; multisine amplitudes {amp}", flush=True)
    sim.close()
    app.close()


if __name__ == "__main__":
    main()

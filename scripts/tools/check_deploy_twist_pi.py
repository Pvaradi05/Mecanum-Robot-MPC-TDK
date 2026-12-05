"""python scripts/tools/check_deploy_twist_pi.py [--steps 400]  (about 1 min, headless)

Checks the reference code of docs/twistpi_valos_robot.md (its first python block, exec'd as is) against the
Mecanum-Tracking-TwistPI-Eval-v0 env: observation, policy output and wheel setpoints, step by step, on one lap
segment of the circle; the env is driven by the md code's own actions."""

import argparse
import os
import re
import sys

from isaaclab.app import AppLauncher

WS = os.path.abspath(os.path.join(os.path.dirname(__file__), "..", ".."))
parser = argparse.ArgumentParser()
parser.add_argument("--steps", type=int, default=400)
AppLauncher.add_app_launcher_args(parser)
args = parser.parse_args()
args.headless = True
app = AppLauncher(args).app

import gymnasium as gym  # noqa: E402
import numpy as np  # noqa: E402
import torch  # noqa: E402

from isaaclab_tasks.utils import parse_env_cfg  # noqa: E402

import mecanum_tracking_ws.tasks  # noqa: E402, F401

md = open(os.path.join(WS, "docs/twistpi_valos_robot.md")).read()
code = re.findall(r"```python\n(.*?)```", md, re.S)[0]
ns: dict = {}
exec(code, ns)
Reference, build_obs, action_to_wheels, load_policy_numpy = (
    ns["Reference"], ns["build_obs"], ns["action_to_wheels"], ns["load_policy_numpy"])

RUN = os.path.join(WS, "logs/rsl_rl/mecanum_tracking_twist_pi/2026-11-25_18-18-11_twist_pi_seed0")
CSV = os.path.join(WS, "source/mecanum_tracking_ws/mecanum_tracking_ws/tasks/manager_based/mecanum_tracking/refs/test_shapes/circle.csv")
jit = torch.jit.load(os.path.join(RUN, "exported/policy.pt")).eval()
pol_np = load_policy_numpy(os.path.join(RUN, "model_239.pt"))

task = "Mecanum-Tracking-TwistPI-Eval-v0"
cfg = parse_env_cfg(task, device="cuda:0", num_envs=1)
cfg.commands.ref_traj.traj_files = [CSV]
cfg.observations.policy.enable_corruption = False
env = gym.make(task, cfg=cfg)
u = env.unwrapped
robot = u.scene["robot"]
wheel_ids, _ = robot.find_joints(
    ["front_left_wheel_joint", "front_right_wheel_joint", "rear_left_wheel_joint", "rear_right_wheel_joint"],
    preserve_order=True)
obs_env = env.reset()[0]["policy"]


def state():
    p = robot.data.root_link_pos_w[0].cpu().numpy().astype(np.float64)
    q = robot.data.root_link_quat_w[0].cpu().numpy().astype(np.float64)
    psi = np.arctan2(2 * (q[0] * q[3] + q[1] * q[2]), 1 - 2 * (q[2] ** 2 + q[3] ** 2))
    v = robot.data.root_link_lin_vel_w[0].cpu().numpy()
    wz = robot.data.root_link_ang_vel_w[0, 2].item()
    c, s = np.cos(psi), np.sin(psi)
    return p[0], p[1], psi, np.array([c * v[0] + s * v[1], -s * v[0] + c * v[1], wz])


x, y, psi, vb = state()
ref = Reference(CSV, pose0=(x, y, psi), loop=False)
last_a = np.zeros(3, np.float32)
err_obs, err_act, err_np, err_whl, pos_err = [], [], [], [], []
for k in range(args.steps):
    x, y, psi, vb = state()
    rows = ref.rows(k * 0.05)
    obs = build_obs(rows, x, y, psi, vb, last_a)
    oe = obs_env[0].cpu().numpy()
    err_obs.append(np.abs(obs - oe))
    with torch.no_grad():
        a = jit(torch.from_numpy(obs)[None])[0].numpy()
        a_env = jit(obs_env.cpu())[0].numpy()
    err_act.append(np.abs(a - a_env).max())
    err_np.append(np.abs(pol_np(obs.astype(np.float64)) - a).max())
    w, _ = action_to_wheels(a.copy())
    pos_err.append(np.hypot(rows[0, 0] - x, rows[0, 1] - y))
    obs_env = env.step(torch.from_numpy(a)[None].to(u.device))[0]["policy"]
    w_env = robot.data.joint_vel_target[0, wheel_ids].cpu().numpy()
    err_whl.append(np.abs(w - w_env).max())
    last_a = a

E = np.stack(err_obs)
print(f"[verify] {args.steps} steps ({args.steps * 0.05:.0f} s of the circle)")
print(f"[verify] obs max |diff|: preview {E[:, :77].max():.2e}, base_vel {E[:, 77:80].max():.2e}, "
      f"last_action {E[:, 80:].max():.2e}; worst index {np.unravel_index(E.argmax(), E.shape)[1]}")
print(f"[verify] action max |diff| (md obs vs env obs, same jit): {max(err_act):.2e}")
print(f"[verify] numpy policy (model_239.pt) vs jit: {max(err_np):.2e}")
print(f"[verify] wheel setpoints max |diff| [rad/s]: {max(err_whl):.2e} at step {int(np.argmax(err_whl))}; without the last step: {max(err_whl[:-1]):.2e}; reset at the last step: {bool(u.episode_length_buf[0].item() == 0)}")
print(f"[verify] position error with the md code in the loop: mean {1000 * np.mean(pos_err[1:]):.2f} mm, "
      f"max {1000 * np.max(pos_err[1:]):.2f} mm")
env.close()
app.close()

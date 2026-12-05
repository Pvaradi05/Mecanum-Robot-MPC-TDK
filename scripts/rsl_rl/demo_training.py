"""Presentation demo: parallel training. Many envs of the TRAINING task (random paths of refs/train_own and
refs/train_own_sharp, random start point, random initial errors, observation noise, mass and friction randomization,
reset when lost or after 20 s) on the blue grid ground, closer together than in training (they may drive over each
other: the envs do not collide), driven by the policy as PPO drives them while it learns: actions SAMPLED from its
Gaussian, the episodes desynchronised (random initial episode lengths, as the runner's init_at_random_ep_len). The
policy is swapped for a later checkpoint of the same run at the given times, so the video shows the learning: the
robots jitter and get lost at iteration 0 and track their references at the end. The robots get a --robot_color chassis
(a recoloured copy of the URDF), every robot the next --window_s seconds of its reference painted on the ground (green)
with the current reference point (red); the camera pulls back from a few robots to the whole crowd.

    D=logs/rsl_rl/mecanum_tracking_torque/2026-10-31_14-06-12_torque_turn_seed0
    python scripts/rsl_rl/demo_training.py --stages 0:$D/model_0.pt 8:$D/model_100.pt 16:$D/model_325.pt \
        --out thesis_media/videos/demo_training.mp4 --headless --enable_cameras
"""

import argparse
import os
import sys

from isaaclab.app import AppLauncher

parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
parser.add_argument("--task", default="Mecanum-Tracking-Torque-Turn-v0")
parser.add_argument("--stages", nargs="+", required=True, metavar="T:CHECKPOINT",
                    help="from sim time T [s] on, the policy of CHECKPOINT (the first T must be 0)")
parser.add_argument("--duration", type=float, default=26.0, help="simulated time [s]")
parser.add_argument("--deterministic", action="store_true", help="the mean action instead of sampling (as in play)")
parser.add_argument("--num_envs", type=int, default=100)
parser.add_argument("--spacing", type=float, default=1.5, help="env spacing [m] (training: 8 m)")
parser.add_argument("--time_scale", type=float, default=1.0, help="reference speed scale (no curriculum)")
parser.add_argument("--window_s", type=float, default=6.0, help="painted part of each reference, from now on [s]")
parser.add_argument("--robot_color", type=float, nargs=3, default=[0.025, 0.025, 0.03], help="chassis RGB")
parser.add_argument("--speed", type=float, default=1.5, help="playback speed (one frame per control step)")
parser.add_argument("--cam_start", type=float, nargs=3, default=[3.5, 38.0, -20.0], metavar=("DIST", "ELEV", "AZIM"),
                    help="camera at the start: distance to the grid centre [m], elevation, azimuth from -y [deg]")
parser.add_argument("--cam_end", type=float, nargs=3, default=[None, 55.0, 10.0], metavar=("DIST", "ELEV", "AZIM"),
                    help="camera at the end (DIST default: the whole grid)")
parser.add_argument("--cam_move", type=float, nargs=2, default=[1.0, 20.0], metavar=("T0", "T1"),
                    help="the camera moves between these sim times [s]")
parser.add_argument("--width", type=int, default=1920)
parser.add_argument("--height", type=int, default=1080)
parser.add_argument("--line_radius", type=float, default=0.012)
parser.add_argument("--marker_scale", type=float, default=0.5)
parser.add_argument("--caption", default="PPO-tanítás  ·  {n} robot párhuzamosan  ·  iteráció {it}",
                    help="bottom-left text ({n}: robots, {it}: iteration of the current checkpoint; '' for none)")
parser.add_argument("--seed", type=int, default=7)
parser.add_argument("--out", required=True)
sys.path.insert(0, os.path.dirname(__file__))
AppLauncher.add_app_launcher_args(parser)
args_cli = parser.parse_args()
args_cli.enable_cameras = True
simulation_app = AppLauncher(args_cli).app

import importlib.metadata as metadata  # noqa: E402
import tempfile  # noqa: E402
import time  # noqa: E402

import gymnasium as gym  # noqa: E402
import imageio  # noqa: E402
import numpy as np  # noqa: E402
import torch  # noqa: E402
from PIL import Image, ImageDraw, ImageFont  # noqa: E402
from rsl_rl.runners import OnPolicyRunner  # noqa: E402

import isaaclab.sim as sim_utils  # noqa: E402
from isaaclab.markers import VisualizationMarkers, VisualizationMarkersCfg  # noqa: E402

from isaaclab_rl.rsl_rl import RslRlVecEnvWrapper, handle_deprecated_rsl_rl_cfg  # noqa: E402
from isaaclab_tasks.utils import parse_env_cfg  # noqa: E402
from isaaclab_tasks.utils.parse_cfg import load_cfg_from_registry  # noqa: E402

import mecanum_tracking_ws.tasks  # noqa: E402, F401
from demo_utils import recoloured_urdf  # noqa: E402
from mecanum_tracking_ws.tasks.manager_based.mecanum_tracking.mdp.traj_utils import (  # noqa: E402
    X_COL,
    Y_COL,
    anchor_to_world,
    sample_table,
)

FONT = "/usr/share/fonts/truetype/dejavu/DejaVuSans.ttf"


def caption(frame: np.ndarray, text: str) -> np.ndarray:
    if not text:
        return frame
    img = Image.fromarray(frame)
    draw = ImageDraw.Draw(img, "RGBA")
    h = img.height
    font = ImageFont.truetype(FONT, h // 36)
    pad = h // 70
    w = draw.textlength(text, font=font)
    draw.rounded_rectangle((2 * pad, h - 4 * pad - font.size, 4 * pad + w, h - 2 * pad), radius=pad,
                           fill=(0, 0, 0, 120))
    draw.text((3 * pad, h - 3 * pad - font.size), text, font=font, fill=(240, 240, 240))
    return np.asarray(img)


def smoothstep(x):
    x = min(max(x, 0.0), 1.0)
    return x * x * (3 - 2 * x)


def main():
    stages = []
    for s in args_cli.stages:
        t, path = s.split(":", 1)
        stages.append((float(t), path))
    stages.sort()
    if stages[0][0] != 0.0:
        raise SystemExit("the first stage must start at 0")

    env_cfg = parse_env_cfg(args_cli.task, device=args_cli.device, num_envs=args_cli.num_envs)
    usd_dir = os.path.join(tempfile.gettempdir(), "IsaacLab", f"usd_demo_train_{os.getpid()}")
    env_cfg.scene.robot.spawn.usd_dir = usd_dir
    env_cfg.scene.robot.spawn.asset_path = recoloured_urdf(env_cfg.scene.robot.spawn.asset_path,
                                                           args_cli.robot_color, usd_dir)
    env_cfg.scene.env_spacing = args_cli.spacing
    env_cfg.seed = args_cli.seed
    env_cfg.curriculum.speed = None
    cmd = env_cfg.commands.ref_traj
    cmd.initial_time_scale = args_cli.time_scale
    cmd.path_vis_num_envs = 0  # painted as a window below
    for marker in cmd.ref_visualizer_cfg.markers.values():
        marker.radius *= args_cli.marker_scale
    env_cfg.viewer.origin_type = "world"
    env_cfg.viewer.resolution = (args_cli.width, args_cli.height)

    agent_cfg = load_cfg_from_registry(args_cli.task, "rsl_rl_cfg_entry_point")
    agent_cfg = handle_deprecated_rsl_rl_cfg(agent_cfg, metadata.version("rsl-rl-lib"))
    env = RslRlVecEnvWrapper(gym.make(args_cli.task, cfg=env_cfg, render_mode="rgb_array"),
                             clip_actions=agent_cfg.clip_actions)
    runner = OnPolicyRunner(env, agent_cfg.to_dict(), log_dir=None, device=agent_cfg.device)

    uenv = env.unwrapped
    term = uenv.command_manager.get_term("ref_traj")
    dt = uenv.step_dt
    path_vis = VisualizationMarkers(
        VisualizationMarkersCfg(
            prim_path="/Visuals/path_window",
            markers={
                "path": sim_utils.CylinderCfg(
                    radius=args_cli.line_radius, height=0.004,
                    visual_material=sim_utils.PreviewSurfaceCfg(diffuse_color=(0.1, 0.85, 0.25)),
                )
            },
        )
    )
    n_pts = 300
    frac = torch.linspace(0.0, 1.0, n_pts, device=uenv.device, dtype=torch.float64)

    def paint_paths():
        tq = term.t.unsqueeze(1) + term.time_scale.double().unsqueeze(1) * args_cli.window_s * frac
        rows = sample_table(term.traj, term.traj_len, term.traj_dt, term.traj_idx, tq, term.cfg.loop)
        rows = anchor_to_world(rows, term.anchor, term.cfg.velocity_in_traj_frame)
        pts = torch.zeros(uenv.num_envs, n_pts, 3, device=uenv.device)
        pts[..., 0] = rows[..., X_COL]
        pts[..., 1] = rows[..., Y_COL]
        pts[..., 2] = uenv.scene.env_origins[:, 2:3] + 0.003
        path_vis.visualize(translations=pts.reshape(-1, 3))

    origins = uenv.scene.env_origins.cpu().numpy()
    center = 0.5 * (origins.min(0) + origins.max(0))
    center[2] = 0.0
    extent = np.ptp(origins[:, :2], axis=0).max() + args_cli.spacing
    d0, e0, a0 = args_cli.cam_start
    d1, e1, a1 = args_cli.cam_end
    d1 = d1 if d1 is not None else 1.0 * extent

    def place_camera(t):
        x = smoothstep((t - args_cli.cam_move[0]) / (args_cli.cam_move[1] - args_cli.cam_move[0]))
        d = np.exp((1 - x) * np.log(d0) + x * np.log(d1))
        e, az = np.radians((1 - x) * e0 + x * e1), np.radians((1 - x) * a0 + x * a1)
        eye = center + d * np.array([np.sin(az) * np.cos(e), -np.cos(az) * np.cos(e), np.sin(e)])
        uenv.viewport_camera_controller.update_view_location(eye=eye, lookat=center)

    # training: desynchronised episodes (OnPolicyRunner.learn, init_at_random_ep_len)
    uenv.episode_length_buf = torch.randint_like(uenv.episode_length_buf, high=int(uenv.max_episode_length))
    obs = env.get_observations()
    paint_paths()
    place_camera(0.0)
    t_warm = time.perf_counter()  # the first frames come out black, the ground texture streams in (wall time)
    for n_warm in range(1000):
        uenv.render()
        if n_warm >= 10 and time.perf_counter() - t_warm > 5.0:
            break

    os.makedirs(os.path.dirname(os.path.abspath(args_cli.out)), exist_ok=True)
    writer = imageio.get_writer(args_cli.out, fps=args_cli.speed / dt, codec="libx264", quality=9, macro_block_size=8)
    n_steps = int(round(args_cli.duration / dt))
    stage, it, t0 = -1, 0, time.perf_counter()
    for k in range(n_steps):
        t = k * dt
        while stage + 1 < len(stages) and t >= stages[stage + 1][0]:
            stage += 1
            runner.load(stages[stage][1])
            actor = runner.alg.get_policy()
            actor.eval()
            it = int(torch.load(stages[stage][1], weights_only=False, map_location="cpu")["iter"])
            print(f"[train-demo] t = {t:.2f} s: {stages[stage][1]} (iteration {it})", flush=True)
        place_camera(t)
        text = args_cli.caption.format(n=uenv.num_envs, it=it) if args_cli.caption else ""
        writer.append_data(caption(uenv.render(), text))
        with torch.inference_mode():
            actions = actor(obs, stochastic_output=not args_cli.deterministic)
            obs, _, _, _ = env.step(actions)
        paint_paths()
        if (k + 1) % 100 == 0:
            print(f"[train-demo] t = {t + dt:.1f} / {args_cli.duration:.1f} s, {time.perf_counter() - t0:.0f} s wall",
                  flush=True)
    writer.close()
    print(f"[train-demo] video -> {args_cli.out} ({n_steps} frames, {args_cli.speed / dt:g} fps)", flush=True)
    env.close()


if __name__ == "__main__":
    main()
    simulation_app.close()

"""Still images of parallel training (thesis figure): a few envs of the TRAINING task (random paths of refs/train_own and
refs/train_own_sharp, random start point, random initial errors, observation noise, mass and friction randomization)
driven by a policy, closer together than in training so that the robots can be told apart, filmed from above at an
angle. Every robot gets the next --window_s seconds of its reference painted on the ground, the current reference
point (red) and the look-ahead (blue) as in the videos. Saves one PNG per --times entry.

    python scripts/rsl_rl/render_training_scene.py --task Mecanum-Tracking-Torque-Turn-v0 \
        --checkpoint logs/rsl_rl/mecanum_tracking_torque/2026-10-31_14-06-12_torque_turn_seed0/model_325.pt \
        --out_dir thesis_media/figures/training_scene --headless --enable_cameras
"""

import argparse
import os

from isaaclab.app import AppLauncher

parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
parser.add_argument("--task", default="Mecanum-Tracking-Torque-Turn-v0")
parser.add_argument("--checkpoint", required=True)
parser.add_argument("--num_envs", type=int, default=25)
parser.add_argument("--spacing", type=float, default=2.2, help="env spacing [m] (training: 8 m)")
parser.add_argument("--time_scale", type=float, default=1.0, help="reference speed scale (no curriculum)")
parser.add_argument("--window_s", type=float, default=10.0, help="painted part of each reference, from now on [s]")
parser.add_argument("--times", type=float, nargs="+", default=[0.0, 1.0, 2.0, 3.0, 5.0, 8.0], help="[s]")
parser.add_argument("--cam_elev", type=float, default=50.0, help="camera elevation above the ground [deg]")
parser.add_argument("--cam_azim", type=float, default=0.0,
                    help="camera azimuth [deg]: 0 = from the front (-y, the default), 45 = from the -x/-y corner")
parser.add_argument("--cam_dist", type=float, default=None, help="eye to grid centre [m] (default: from the grid)")
parser.add_argument("--lookat_dy", type=float, default=0.0, help="look this far towards the camera [m]")
parser.add_argument("--width", type=int, default=2400)
parser.add_argument("--height", type=int, default=1500)
parser.add_argument("--line_radius", type=float, default=0.008)
parser.add_argument("--marker_scale", type=float, default=0.35)
parser.add_argument("--seed", type=int, default=3)
parser.add_argument("--out_dir", required=True)
parser.add_argument("--settle_renders", type=int, default=0,
                    help="extra renders (no physics step) before each capture, so the temporal anti-aliasing has no "
                         "ghosts of earlier robot positions (default 0: capture right after the step)")
parser.add_argument("--prefix", default="training_scene", help="file name prefix of the PNGs")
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
from rsl_rl.runners import OnPolicyRunner  # noqa: E402

import isaaclab.sim as sim_utils  # noqa: E402
from isaaclab.markers import VisualizationMarkers, VisualizationMarkersCfg  # noqa: E402

from isaaclab_rl.rsl_rl import RslRlVecEnvWrapper, handle_deprecated_rsl_rl_cfg  # noqa: E402
from isaaclab_tasks.utils import parse_env_cfg  # noqa: E402
from isaaclab_tasks.utils.parse_cfg import load_cfg_from_registry  # noqa: E402

import mecanum_tracking_ws.tasks  # noqa: E402, F401
from mecanum_tracking_ws.tasks.manager_based.mecanum_tracking.mdp.traj_utils import (  # noqa: E402
    X_COL,
    Y_COL,
    anchor_to_world,
    sample_table,
)


def main():
    env_cfg = parse_env_cfg(args_cli.task, device=args_cli.device, num_envs=args_cli.num_envs)
    env_cfg.scene.robot.spawn.usd_dir = os.path.join(tempfile.gettempdir(), "IsaacLab", f"usd_scene_{os.getpid()}")
    env_cfg.scene.env_spacing = args_cli.spacing
    env_cfg.seed = args_cli.seed
    env_cfg.curriculum.speed = None
    cmd = env_cfg.commands.ref_traj
    cmd.initial_time_scale = args_cli.time_scale
    cmd.path_vis_num_envs = 0  # the whole lap of a smooth training path is ~7 m: painted here as a window instead
    for marker in cmd.ref_visualizer_cfg.markers.values():
        marker.radius *= args_cli.marker_scale
    env_cfg.viewer.origin_type = "world"
    env_cfg.viewer.resolution = (args_cli.width, args_cli.height)

    agent_cfg = load_cfg_from_registry(args_cli.task, "rsl_rl_cfg_entry_point")
    agent_cfg = handle_deprecated_rsl_rl_cfg(agent_cfg, metadata.version("rsl-rl-lib"))
    env = RslRlVecEnvWrapper(gym.make(args_cli.task, cfg=env_cfg, render_mode="rgb_array"),
                             clip_actions=agent_cfg.clip_actions)
    runner = OnPolicyRunner(env, agent_cfg.to_dict(), log_dir=None, device=agent_cfg.device)
    runner.load(args_cli.checkpoint)
    policy = runner.get_inference_policy(device=env.device)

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
    n_pts = 600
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

    # camera: the whole grid, from --cam_azim (0: the front, -y) at --cam_elev
    origins = uenv.scene.env_origins.cpu().numpy()
    center = 0.5 * (origins.min(0) + origins.max(0))
    center[2] = 0.0
    extent = np.ptp(origins[:, :2], axis=0).max() + args_cli.spacing
    dist = args_cli.cam_dist or 1.05 * extent
    elev = np.radians(args_cli.cam_elev)
    azim = np.radians(args_cli.cam_azim)
    back = np.array([-np.sin(azim), -np.cos(azim)])  # horizontal direction from the grid to the camera
    center[:2] += args_cli.lookat_dy * back  # the near rows look further apart: centre the grid in the image
    eye = center + dist * np.array([back[0] * np.cos(elev), back[1] * np.cos(elev), np.sin(elev)])
    uenv.viewport_camera_controller.update_view_location(eye=eye, lookat=center)
    cam = uenv.sim.stage.GetPrimAtPath(env_cfg.viewer.cam_prim_path)
    cam_info = {a: cam.GetAttribute(a).Get() for a in ("focalLength", "horizontalAperture", "verticalAperture")
                if cam.IsValid() and cam.GetAttribute(a)}
    print(f"[scene] num_envs {uenv.num_envs}, spacing {args_cli.spacing} m, seed {args_cli.seed}, "
          f"robot {env_cfg.scene.robot.spawn.asset_path}", flush=True)
    print(f"[scene] camera eye {np.round(eye, 4).tolist()} lookat {np.round(center, 4).tolist()} "
          f"(azimuth {args_cli.cam_azim} deg, elevation {args_cli.cam_elev} deg, distance {dist:.3f} m), "
          f"{args_cli.width} x {args_cli.height} px, {cam_info}", flush=True)

    obs = env.get_observations()
    paint_paths()
    t_warm = time.perf_counter()  # the rgb annotator's first frames are black, the ground texture streams in
    for n_warm in range(1000):
        uenv.render()
        if n_warm >= 10 and time.perf_counter() - t_warm > 5.0:
            break
    os.makedirs(args_cli.out_dir, exist_ok=True)
    capture = {int(round(t / dt)): t for t in args_cli.times}
    for step in range(max(capture) + 1):
        if step in capture:
            out = os.path.join(args_cli.out_dir, f"{args_cli.prefix}_t{capture[step]:04.1f}s.png")
            for _ in range(args_cli.settle_renders):
                uenv.render()
            imageio.imwrite(out, uenv.render())
            print(f"[scene] {out}", flush=True)
            if args_cli.settle_renders:  # (printed only with the new option: default output unchanged)
                rel = (uenv.scene["robot"].data.root_pos_w - uenv.scene.env_origins).cpu().numpy()
                print(f"[scene] robot xy w.r.t. env origin [m]: {np.round(rel[:, :2], 3).tolist()}", flush=True)
        with torch.inference_mode():
            obs, _, _, _ = env.step(policy(obs))
        paint_paths()
    env.close()


if __name__ == "__main__":
    main()
    simulation_app.close()

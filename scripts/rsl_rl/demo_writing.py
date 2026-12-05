"""Presentation demo: a controller drives one reference (e.g. the handwritten MOGI of tools/gen_text_reference.py) and the
robot draws its path behind it (a red line) on a plain blue ground (the grid's blue without the grid), filmed from
straight above with a fixed camera that frames the whole reference. The reference itself is not painted: what appears is
what the robot drove.

The protocol of play_shapes.py / eval_tracking.py (Torque-Eval task, s = 1, no DR / curriculum, start at the env origin
with heading psi_r(0), one pass with loop=False); --obs_noise as in the final evaluations. The video is fast-forwarded
uniformly by --speedup (frames are dropped, the simulation runs in real time steps), with --lead_s still frames before
the start and --hold_s after the end.

    R=$(grep -- "^--mpc_Q" logs/eval/nmpc_bo_bryson_noise_table.md)
    python scripts/rsl_rl/demo_writing.py --controller nmpc $R --obs_noise \
        --traj logs/videos/demo/mogi_ref/mogi.csv --out thesis_media/videos/demo_mogi_nmpc.mp4 --headless --enable_cameras
"""

import argparse
import os
import sys

from isaaclab.app import AppLauncher

parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
parser.add_argument("--task", default="Mecanum-Tracking-Torque-Eval-v0")
parser.add_argument("--controller", choices=["policy", "mpc", "nmpc"], default="nmpc")
parser.add_argument("--traj", required=True, help="reference csv (mpc/tables.py columns)")
parser.add_argument("--out", required=True, help="output .mp4")
parser.add_argument("--obs_noise", action="store_true", help="the policy's training observation noise (eval_tracking.py)")
parser.add_argument("--speedup", type=float, default=5.0, help="playback speed")
parser.add_argument("--fps", type=float, default=30.0)
parser.add_argument("--lead_s", type=float, default=1.0, help="still frames before the start [s of video]")
parser.add_argument("--extra_s", type=float, default=1.0, help="simulate this long after the reference ends [sim s]")
parser.add_argument("--hold_s", type=float, default=3.0, help="still frames at the end [s of video]")
parser.add_argument("--width", type=int, default=1920)
parser.add_argument("--height", type=int, default=1080)
parser.add_argument("--margin", type=float, default=0.55, help="free ground around the reference in the frame [m]")
parser.add_argument("--line_radius", type=float, default=0.022, help="half width of the drawn line [m]")
parser.add_argument("--line_color", type=float, nargs=3, default=[0.75, 0.02, 0.02], help="linear RGB")
parser.add_argument("--ground_color", type=float, nargs=3, default=[0.040, 0.093, 0.185],
                    help="linear RGB of the plain ground (default: the blue of the grid ground)")
parser.add_argument("--caption", default=None, help="text in the bottom left corner (default: controller and speed; "
                    "'' for none)")
parser.add_argument("--max_steps", type=int, default=None, help="debug: stop after this many control steps")
parser.add_argument("--seed", type=int, default=0)
sys.path.insert(0, os.path.dirname(__file__))
import cli_args  # isort: skip  # noqa: E402
from mpc_controller import MPCController, add_mpc_args, robot_state  # isort: skip  # noqa: E402

add_mpc_args(parser)
cli_args.add_rsl_rl_args(parser)
AppLauncher.add_app_launcher_args(parser)
args_cli = parser.parse_args()
if args_cli.controller == "policy" and not args_cli.checkpoint:
    parser.error("--checkpoint <model.pt> is required for --controller policy")
IS_MPC = args_cli.controller in ("mpc", "nmpc")
args_cli.enable_cameras = True
simulation_app = AppLauncher(args_cli).app

import importlib.metadata as metadata  # noqa: E402
import tempfile  # noqa: E402
import time  # noqa: E402

import gymnasium as gym  # noqa: E402
import imageio  # noqa: E402
import numpy as np  # noqa: E402
import omni.usd  # noqa: E402
import torch  # noqa: E402
from PIL import Image, ImageDraw, ImageFont  # noqa: E402
from pxr import UsdGeom  # noqa: E402
from rsl_rl.runners import OnPolicyRunner  # noqa: E402

import isaaclab.sim as sim_utils  # noqa: E402
from isaaclab.markers import VisualizationMarkers, VisualizationMarkersCfg  # noqa: E402

from isaaclab_rl.rsl_rl import RslRlVecEnvWrapper, handle_deprecated_rsl_rl_cfg  # noqa: E402
from isaaclab_tasks.utils import parse_env_cfg  # noqa: E402
from isaaclab_tasks.utils.parse_cfg import load_cfg_from_registry  # noqa: E402

import mecanum_tracking_ws.tasks  # noqa: E402, F401
from mecanum_tracking_ws.tasks.manager_based.mecanum_tracking.tracking_env_cfg import robot_module  # noqa: E402

FONT = "/usr/share/fonts/truetype/dejavu/DejaVuSans.ttf"
CAMERA = "/OmniverseKit_Persp"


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
                           fill=(0, 0, 0, 110))
    draw.text((3 * pad, h - 3 * pad - font.size), text, font=font, fill=(240, 240, 240))
    return np.asarray(img)


def flat_ground(color):
    """Bind a plain material to the ground (the grid lines are its default material's texture)."""
    cfg = sim_utils.PreviewSurfaceCfg(diffuse_color=tuple(color), roughness=0.8, metallic=0.0)
    cfg.func("/World/Looks/PlainGround", cfg)
    sim_utils.bind_visual_material("/World/ground", "/World/Looks/PlainGround")


def top_down_camera(uenv, center, half_w, half_h):
    """Camera straight above center (image up = +y), high enough to show +-half_w by +-half_h."""
    stage = omni.usd.get_context().get_stage()
    cam = UsdGeom.Camera(stage.GetPrimAtPath(CAMERA))
    f, ap = cam.GetFocalLengthAttr().Get(), cam.GetHorizontalApertureAttr().Get()
    tan_h = ap / 2 / f
    tan_v = tan_h * args_cli.height / args_cli.width
    z = max(half_w / tan_h, half_h / tan_v)
    eye = np.array([center[0], center[1] - 1e-3 * z, z])
    uenv.viewport_camera_controller.update_view_location(eye=eye, lookat=np.array([center[0], center[1], 0.0]))
    print(f"[demo] camera {z:.2f} m above ({center[0]:.2f}, {center[1]:.2f}), focal {f:.2f}, aperture {ap:.2f}")


def main():
    traj = os.path.abspath(args_cli.traj)
    table = np.loadtxt(traj, delimiter=",", skiprows=1)
    env_cfg = parse_env_cfg(args_cli.task, device=args_cli.device, num_envs=1)
    env_cfg.scene.robot.spawn.usd_dir = os.path.join(tempfile.gettempdir(), "IsaacLab", f"usd_demo_{os.getpid()}")
    cmd = env_cfg.commands.ref_traj
    cmd.traj_files, cmd.fixed_assignment, cmd.random_start = [traj], True, False
    cmd.initial_time_scale = 1.0
    cmd.loop = False
    cmd.start_offset = (0.0, 0.0, 0.0)
    cmd.debug_vis = False  # no reference markers: only the robot and the line it draws
    env_cfg.curriculum.speed = None
    env_cfg.observations.policy.enable_corruption = args_cli.obs_noise
    env_cfg.events.physics_material = None
    env_cfg.events.base_mass = None
    env_cfg.events.reset_base.params["pose_range"] = {"x": (0.0, 0.0), "y": (0.0, 0.0), "yaw": (0.0, 0.0)}
    env_cfg.seed = args_cli.seed
    lap = table[-1, 0]
    env_cfg.episode_length_s = lap + args_cli.extra_s + 5.0
    env_cfg.viewer.origin_type = "world"
    env_cfg.viewer.resolution = (args_cli.width, args_cli.height)

    if IS_MPC:
        env = RslRlVecEnvWrapper(gym.make(args_cli.task, cfg=env_cfg, render_mode="rgb_array"), clip_actions=None)
    else:
        agent_cfg = load_cfg_from_registry(args_cli.task, "rsl_rl_cfg_entry_point")
        agent_cfg = handle_deprecated_rsl_rl_cfg(agent_cfg, metadata.version("rsl-rl-lib"))
        env = RslRlVecEnvWrapper(gym.make(args_cli.task, cfg=env_cfg, render_mode="rgb_array"),
                                 clip_actions=agent_cfg.clip_actions)
        runner = OnPolicyRunner(env, agent_cfg.to_dict(), log_dir=None, device=agent_cfg.device)
        runner.load(args_cli.checkpoint)
        policy = runner.get_inference_policy(device=env.device)

    uenv = env.unwrapped
    robot = uenv.scene["robot"]
    term = uenv.command_manager.get_term("ref_traj")
    dt = uenv.step_dt
    rb = robot_module(env_cfg.robot_name)
    wheel_ids, _ = robot.find_joints(rb.WHEEL_JOINT_NAMES, preserve_order=True)
    wheel_sign = torch.tensor(rb.WHEEL_JOINT_SIGNS, device=uenv.device)
    torque_term = uenv.action_manager.get_term("wheel_torque") if "wheel_torque" in uenv.action_manager.active_terms \
        else None
    if IS_MPC and torque_term is None:
        raise SystemExit("the MPC commands wheel torques: use a Torque task")
    flat_ground(args_cli.ground_color)
    trail_vis = VisualizationMarkers(
        VisualizationMarkersCfg(
            prim_path="/Visuals/robot_trail",
            markers={
                "trail": sim_utils.CylinderCfg(
                    radius=args_cli.line_radius, height=0.002,
                    visual_material=sim_utils.PreviewSurfaceCfg(diffuse_color=tuple(args_cli.line_color),
                                                                roughness=0.6),
                )
            },
        )
    )

    obs = env.get_observations()
    # the reference in the world (anchored on the robot's start pose), framed with --margin
    a = term.anchor[0].cpu().numpy()
    c, s = np.cos(a[2]), np.sin(a[2])
    ref_w = np.c_[a[0] + c * table[:, 1] - s * table[:, 2], a[1] + s * table[:, 1] + c * table[:, 2]]
    lo, hi = ref_w.min(0) - args_cli.margin, ref_w.max(0) + args_cli.margin
    top_down_camera(uenv, (lo + hi) / 2, (hi[0] - lo[0]) / 2, (hi[1] - lo[1]) / 2)
    trail_vis.visualize(translations=torch.tensor([[0.0, 0.0, -10.0]], device=uenv.device))  # hidden
    t_warm = time.perf_counter()  # the first frames come out black, the textures stream in (wall time)
    for n_warm in range(1000):
        uenv.render()
        if n_warm >= 10 and time.perf_counter() - t_warm > 4.0:
            break

    who = {"nmpc": "NMPC", "mpc": "LTV-MPC", "policy": "RL"}[args_cli.controller]
    text = args_cli.caption if args_cli.caption is not None else f"{who}  ·  {args_cli.speedup:g}× gyorsítva"
    os.makedirs(os.path.dirname(os.path.abspath(args_cli.out)), exist_ok=True)
    writer = imageio.get_writer(args_cli.out, fps=args_cli.fps, codec="libx264", quality=9, macro_block_size=8)
    frame = caption(uenv.render(), text)
    for _ in range(round(args_cli.lead_s * args_cli.fps)):
        writer.append_data(frame)
    if IS_MPC:
        mpc = MPCController(1, rb, env_cfg, dt, args_cli, kind="nmpc" if args_cli.controller == "nmpc" else "ltv")

    n_steps = int((lap + args_cli.extra_s) / dt)
    if args_cli.max_steps:
        n_steps = min(n_steps, args_cli.max_steps)
    z_line = 0.004
    trail = [robot.data.root_pos_w[0, :2].cpu().tolist() + [z_line]]
    errs, n_written, lost = [], 0, False
    t0 = time.perf_counter()
    for k in range(n_steps):
        with torch.inference_mode():
            if IS_MPC:
                w_all = (robot.data.joint_vel[:, wheel_ids] * wheel_sign).double().cpu().numpy()
                u, _ = mpc(robot_state(robot), term.preview_w.double().cpu().numpy(), w_all)
                actions = torch.tensor(u, dtype=torch.float32, device=uenv.device) * wheel_sign / torque_term.cfg.scale
            else:
                actions = policy(obs)
            obs, _, dones, _ = env.step(actions)
        if bool(dones[0]):
            lost = bool(uenv.termination_manager.get_term("deviation")[0])
            print(f"[demo] episode ended at step {k} (lost: {lost})", flush=True)
            break
        pos = robot.data.root_pos_w[0].cpu().numpy()
        r = term.ref_now[0].cpu().numpy()
        errs.append(float(np.hypot(r[1] - pos[0], r[2] - pos[1])))
        trail.append([pos[0], pos[1], z_line])
        if (k + 1) * dt < n_written * args_cli.speedup / args_cli.fps:
            continue  # fast-forward: no frame for this step
        n_written += 1
        trail_vis.visualize(translations=torch.tensor(trail, device=uenv.device))
        frame = caption(uenv.render(), text)
        writer.append_data(frame)
        if n_written % 100 == 0:
            print(f"[demo] t = {(k + 1) * dt:6.1f} / {n_steps * dt:.1f} s, error {1000 * errs[-1]:.1f} mm, "
                  f"{time.perf_counter() - t0:.0f} s wall", flush=True)
    trail_vis.visualize(translations=torch.tensor(trail, device=uenv.device))
    frame = caption(uenv.render(), text)
    for _ in range(round(args_cli.hold_s * args_cli.fps)):
        writer.append_data(frame)
    writer.close()
    if not args_cli.max_steps:
        imageio.imwrite(os.path.splitext(args_cli.out)[0] + "_last.png", uenv.render())
    print(f"[demo] position error mean {1000 * np.mean(errs):.2f} mm, max {1000 * np.max(errs):.2f} mm, lost {lost}; "
          f"video -> {args_cli.out} ({n_written} + still frames, {args_cli.fps:g} fps, {args_cli.speedup:g}x)",
          flush=True)
    env.close()


if __name__ == "__main__":
    main()
    simulation_app.close()

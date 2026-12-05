"""Helpers of the presentation videos (play_shapes.py --robot_color, demo_training.py), without Isaac Lab imports."""

import os
import re


def recoloured_urdf(urdf: str, rgb, out_dir: str) -> str:
    """A copy of the URDF with the chassis material in rgb and absolute mesh paths (only the colour changes: the same
    meshes, masses and joints, so the same plant)."""
    with open(urdf) as f:
        text = f.read()
    text, n = re.subn(r'(<material name="chassis"><color rgba=")[^"]*(")',
                      lambda m: f"{m.group(1)}{rgb[0]} {rgb[1]} {rgb[2]} 1{m.group(2)}", text)
    if n == 0:
        raise ValueError(f"no chassis material in {urdf}")
    text = text.replace('filename="meshes/', f'filename="{os.path.join(os.path.dirname(os.path.abspath(urdf)), "meshes")}/')
    os.makedirs(out_dir, exist_ok=True)
    out = os.path.join(out_dir, "robot_demo.urdf")
    with open(out, "w") as f:
        f.write(text)
    return out

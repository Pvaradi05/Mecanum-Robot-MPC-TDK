"""Handoff 5: assembles results/thesis/07_figures/REPORT_figures.md from experiments/thesis/report_figures_template.md
(hand-written: commands, choices, deviations) and generated material:
  {{INCLUDE <file>}}   a markdown file of 07_figures (without its first heading line)
  {{SCENE_CAMERAS}}    Task A: envs, spacing, seed, camera of each run (parsed from the runs' logs, also written to
                       07_figures/scene_cameras.json)
  {{PATHS_TABLE}}      Task C: example_paths_table.csv
  {{RENDER_CAMERAS}}   Tasks B2, D: render_cameras.json
  {{VIDEOS}}           Task E: the MP4 files (duration, frame rate, size)
  {{FILES}}            every file of 07_figures with its pixel size for PNGs

    python experiments/thesis/t7_report.py
"""
import csv
import glob
import json
import os
import re

import numpy as np

ROOT = os.path.abspath(os.path.join(os.path.dirname(__file__), "..", ".."))
OUT = os.path.join(ROOT, "results", "thesis", "07_figures")
TEMPLATE = os.path.join(os.path.dirname(__file__), "report_figures_template.md")
VIDEOS = [("accuracy_circle_s100_nmpc_ofnmpc.mp4", "1× (real time)"),
          ("demo_recovery_ofnmpc_100cm_135deg.mp4", "2× (still of the start, then 2× until 1.2 s after settling)")]


def include(name):
    with open(os.path.join(OUT, name)) as f:
        lines = f.read().rstrip("\n").split("\n")
    if lines and lines[0].startswith("# "):
        lines = lines[1:]
    return "\n".join(lines).strip("\n")


def scene_cameras():
    runs = {}
    for log in sorted(glob.glob(os.path.join(ROOT, "logs", "eval", "thesis_figures", "scene_*", "run.log"))):
        name = os.path.basename(os.path.dirname(log))
        txt = open(log, errors="replace").read()
        m1 = re.search(r"\[scene\] num_envs (\d+), spacing ([\d.]+) m, seed (\d+), robot (\S+)", txt)
        m2 = re.search(r"\[scene\] camera eye (\[[^\]]+\]) lookat (\[[^\]]+\]) \(azimuth ([-\d.]+) deg, elevation "
                       r"([-\d.]+) deg, distance ([\d.]+) m\), (\d+) x (\d+) px, (\{.*\})", txt)
        pngs = re.findall(r"\[scene\] (\S+\.png)", txt)
        cam = eval(m2.group(8))  # {'focalLength': .., 'horizontalAperture': .., 'verticalAperture': ..}
        fov = float(np.degrees(2 * np.arctan(cam["horizontalAperture"] / 2 / cam["focalLength"])))
        runs[name] = {
            "num_envs": int(m1.group(1)), "spacing_m": float(m1.group(2)), "seed": int(m1.group(3)),
            "robot_urdf": os.path.relpath(m1.group(4), ROOT), "eye_m": json.loads(m2.group(1)),
            "look_at_m": [round(v, 4) for v in json.loads(m2.group(2))], "azimuth_deg": float(m2.group(3)),
            "elevation_deg": float(m2.group(4)), "distance_m": float(m2.group(5)),
            "resolution_px": [int(m2.group(6)), int(m2.group(7))], "focal_length_mm": round(cam["focalLength"], 4),
            "horizontal_aperture_mm": round(cam["horizontalAperture"], 4), "horizontal_fov_deg": round(fov, 2),
            "files": [os.path.basename(p) for p in pngs],
        }
    with open(os.path.join(OUT, "scene_cameras.json"), "w") as f:
        json.dump(runs, f, indent=2)
    L = ["| run | envs | spacing [m] | seed | eye [m] | look-at [m] | azimuth / elevation [°] | distance [m] | "
         "lens | resolution [px] | files |", "|---|---|---|---|---|---|---|---|---|---|---|"]
    for n, r in runs.items():
        L.append(f"| {n} | {r['num_envs']} | {r['spacing_m']:g} | {r['seed']} | {r['eye_m']} | {r['look_at_m']} | "
                 f"{r['azimuth_deg']:g} / {r['elevation_deg']:g} | {r['distance_m']:g} | perspective, focal "
                 f"{r['focal_length_mm']} mm, aperture {r['horizontal_aperture_mm']} mm ({r['horizontal_fov_deg']}° "
                 f"horizontal) | {r['resolution_px'][0]} × {r['resolution_px'][1]} | "
                 + ", ".join(f"`{p}`" for p in r["files"]) + " |")
    L += ["", "Robot model of every run: `" + ", ".join(sorted({r['robot_urdf'] for r in runs.values()})) + "`."]
    return "\n".join(L)


def paths_table():
    with open(os.path.join(OUT, "example_paths_table.csv")) as f:
        rows = list(csv.DictReader(f))
    L = ["| kind | file | length [m] | duration [s] | tightest turn radius [m] | turns < 0.1 m | corners | largest "
         "turning angle [°] | limit in the text | within |", "|---|---|---|---|---|---|---|---|---|---|"]
    for r in rows:
        L.append(f"| {r['kind']} | `{r['file']}` | {r['length_m']} | {r['duration_s']} | {r['tightest_radius_m']} | "
                 f"{r['n_tight_turns_below_0.1m'] or '–'} | {r['n_corners'] or '–'} | "
                 f"{r['largest_turning_angle_deg'] or '–'} | {r['text_limit']} | {r['within_limit']} |")
    return "\n".join(L)


def render_cameras():
    with open(os.path.join(OUT, "render_cameras.json")) as f:
        d = json.load(f)
    L = [f"Renderer: {d['renderer']}, {d['spp']} samples per pixel. Colours (linear RGB): "
         + ", ".join(f"{k} {tuple(round(v, 3) for v in c)}" for k, c in d["colors_rgb"].items())
         + f"; see-through rollers at opacity {d['roller_opacity_transparent_views']:g}.", "",
         "| view | projection | eye [m] | look-at [m] | up | extent / lens | resolution [px] | shown |",
         "|---|---|---|---|---|---|---|---|"]
    for n, v in d["views"].items():
        ext = (f"orthographic {v['ortho_width_m'] * 1e3:g} × {v['ortho_height_m'] * 1e3:g} mm" if v["projection"] ==
               "orthographic" else f"focal {v['focal_length_mm']:g} mm on {v['horizontal_aperture_mm']:g} mm film "
               f"({v['horizontal_fov_deg']}° horizontal)")
        L.append(f"| `{n}.png` | {v['projection']} | {v['eye_m']} | {v['look_at_m']} | {v['up']} | {ext} | "
                 f"{v['resolution_px'][0]} × {v['resolution_px'][1]} | {', '.join(v['groups'])}"
                 + (f"; {v['composite']}" if "composite" in v else "") + " |")
    L += ["", "World frame of the render stage: the wheel group has the front_left wheel's centre at (0, 0, 30.28 mm) "
          "with the axle along y and roller 00 lowest; the roller of `roller_spheres` is roller 00 in its own frame "
          "(axis = x) at (0, 10, 1) m; the robot's base_link is at (5, 0, 71.78 mm) (wheels on z = 0)."]
    return "\n".join(L)


def videos():
    import imageio.v2 as imageio
    L = ["| file | duration [s] | frame rate [1/s] | resolution [px] | size [MB] | speed-up |", "|---|---|---|---|---|---|"]
    for name, speed in VIDEOS:
        p = os.path.join(ROOT, "thesis_media", "videos", name)
        if not os.path.exists(p):
            L.append(f"| `thesis_media/videos/{name}` | not made | | | | |")
            continue
        r = imageio.get_reader(p)
        m = r.get_meta_data()
        n = r.count_frames()
        L.append(f"| `thesis_media/videos/{name}` | {n / m['fps']:.1f} | {m['fps']:g} | {m['size'][0]} × {m['size'][1]} | "
                 f"{os.path.getsize(p) / 1e6:.1f} | {speed} |")
        r.close()
    return "\n".join(L)


def files():
    from PIL import Image
    L = []
    for f in sorted(os.listdir(OUT)):
        p = os.path.join(OUT, f)
        extra = ""
        if f.endswith(".png"):
            extra = " ({} × {} px)".format(*Image.open(p).size)
        L.append(f"- `{f}`{extra}")
    return "\n".join(L)


def main():
    text = open(TEMPLATE).read()
    text = re.sub(r"\{\{INCLUDE ([\w.]+)\}\}", lambda m: include(m.group(1)), text)
    for key, fn in (("SCENE_CAMERAS", scene_cameras), ("PATHS_TABLE", paths_table),
                    ("RENDER_CAMERAS", render_cameras), ("VIDEOS", videos)):
        if "{{" + key + "}}" in text:
            text = text.replace("{{" + key + "}}", fn())
    out = os.path.join(OUT, "REPORT_figures.md")
    with open(out, "w") as f:  # first without the file list, so that the list includes the report itself
        f.write(text)
    with open(out, "w") as f:
        f.write(text.replace("{{FILES}}", files()))
    print(f"wrote {out}")


if __name__ == "__main__":
    main()

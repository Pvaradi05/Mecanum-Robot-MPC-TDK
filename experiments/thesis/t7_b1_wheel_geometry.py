"""Handoff 5, Task B1: the roller-level wheel model as it is in assets/robots/own_mecanum/robot_measured.urdf, checked
against the thesis text of Sec. 3.3, and exported for one wheel (front_left) in the wheel frame (axle = y).

Reads the URDF only (xml + numpy; the roller mesh bounds with trimesh if it is importable). Writes
results/thesis/07_figures/wheel_geometry.json, wheel_rollers.csv, wheel_spheres.csv, wheel_check.md.

    python experiments/thesis/t7_b1_wheel_geometry.py
"""
import csv
import json
import os
import xml.etree.ElementTree as ET

import numpy as np

ROOT = os.path.abspath(os.path.join(os.path.dirname(__file__), "..", ".."))
URDF = os.path.join(ROOT, "assets", "robots", "own_mecanum", "robot_measured.urdf")
OUT = os.path.join(ROOT, "results", "thesis", "07_figures")
WHEELS = ["front_left", "front_right", "rear_left", "rear_right"]
WHEEL = "front_left"
WHEEL_RADIUS = 0.03028  # robots/own_mecanum.py WHEEL_RADIUS (the rolling radius the controllers use) [m]


def rpy_matrix(r, p, y):
    """URDF convention: R = Rz(y) Ry(p) Rx(r)."""
    cr, sr, cp, sp, cy, sy = np.cos(r), np.sin(r), np.cos(p), np.sin(p), np.cos(y), np.sin(y)
    Rx = np.array([[1, 0, 0], [0, cr, -sr], [0, sr, cr]])
    Ry = np.array([[cp, 0, sp], [0, 1, 0], [-sp, 0, cp]])
    Rz = np.array([[cy, -sy, 0], [sy, cy, 0], [0, 0, 1]])
    return Rz @ Ry @ Rx


def origin(el):
    o = el.find("origin") if el is not None else None
    xyz = np.array([float(v) for v in o.get("xyz", "0 0 0").split()]) if o is not None else np.zeros(3)
    rpy = [float(v) for v in o.get("rpy", "0 0 0").split()] if o is not None else [0.0, 0.0, 0.0]
    return xyz, rpy_matrix(*rpy), rpy


def load():
    root = ET.parse(URDF).getroot()
    links = {l.get("name"): l for l in root.findall("link")}
    joints = {j.find("child").get("link"): j for j in root.findall("joint")}
    return root, links, joints


def wheel_model(links, joints, wheel):
    """Rollers and spheres of one wheel, in that wheel's link frame."""
    hub = links[f"{wheel}_wheel"]
    wj = joints[f"{wheel}_wheel"]
    w_axis = np.array([float(v) for v in wj.find("axis").get("xyz").split()])
    rollers = []
    names = sorted(n for n in links if n.startswith(f"{wheel}_roller_"))
    for k, name in enumerate(names):
        j = joints[name]
        t, R, rpy = origin(j)
        axis_local = np.array([float(v) for v in j.find("axis").get("xyz").split()])
        a = R @ axis_local
        lim = j.find("limit")
        radial = t - (t @ w_axis) * w_axis
        e_r = radial / np.linalg.norm(radial)
        incl_plane = np.degrees(np.arcsin(abs(a @ w_axis)))  # angle between the roller axis and the wheel plane
        e_t = np.cross(w_axis, e_r)  # the rim's tangent direction at the roller centre
        signed = np.degrees(np.arctan2(a @ w_axis, a @ e_t))  # roller axis vs tangent, signed (chirality)
        signed = (signed + 90.0) % 180.0 - 90.0
        spheres, other = [], []
        for col in links[name].findall("collision"):
            g = col.find("geometry")[0]
            ct, _, _ = origin(col)
            if g.tag == "sphere":
                c = t + R @ ct
                r = float(g.get("radius"))
                d_axis = np.linalg.norm(c - (c @ w_axis) * w_axis)
                spheres.append({"roller": k, "sphere": len(spheres), "s_along_roller_m": float(ct @ axis_local),
                                "center_m": c.tolist(), "radius_m": r, "center_to_axle_m": float(d_axis),
                                "outermost_to_axle_m": float(d_axis + r)})
            else:
                other.append(g.tag)
        vis = links[name].find("visual/geometry")[0]
        rollers.append({
            "index": k, "link": name, "joint": j.get("name"), "joint_type": j.get("type"),
            "joint_limits": None if lim is None else {kk: float(v) for kk, v in lim.attrib.items()},
            "joint_damping_Nms_per_rad": float(j.find("dynamics").get("damping")) if j.find("dynamics") is not None
            else None,
            "center_m": t.tolist(), "center_to_axle_m": float(np.linalg.norm(radial)), "rpy_rad": rpy,
            "axis": a.tolist(), "inclination_to_wheel_plane_deg": float(incl_plane),
            "angle_to_axle_deg": float(90.0 - incl_plane), "signed_angle_to_rim_tangent_deg": float(signed),
            "axis_dot_radial": float(a @ e_r),
            "visual": vis.tag + (":" + os.path.basename(vis.get("filename")) if vis.get("filename") else ""),
            "collision_spheres": spheres, "collision_other": other,
        })
    hub_vis = hub.find("visual")
    hg = hub_vis.find("geometry")[0]
    hub_info = {"link": f"{wheel}_wheel", "joint": wj.get("name"), "joint_type": wj.get("type"),
                "axis": w_axis.tolist(), "visual": hg.tag, "visual_radius_m": float(hg.get("radius")),
                "visual_length_m": float(hg.get("length")), "visual_rpy_rad": origin(hub_vis)[2],
                "collision_elements": [c.find("geometry")[0].tag for c in hub.findall("collision")],
                "pose_in_base_m": origin(wj)[0].tolist()}
    return hub_info, rollers


def roller_mesh_info():
    try:
        import trimesh
    except ImportError:
        return None
    m = trimesh.load(os.path.join(os.path.dirname(URDF), "meshes", "roller.stl"))
    v = m.vertices
    r = np.hypot(v[:, 1], v[:, 2])
    xs = np.unique(np.round(v[:, 0], 6))  # the mesh is built from rings of vertices at these s
    ring_r = np.array([r[np.isclose(v[:, 0], x, atol=1e-6)].max() for x in xs])
    prof = [{"s_m": float(s), "mesh_radius_m": float(np.interp(s, xs, ring_r))}
            for s in [-0.01275, -0.00765, -0.00255, 0.00255, 0.00765, 0.01275]]
    return {"bounds_m": m.bounds.tolist(), "length_m": float(np.ptp(v[:, 0])), "max_radius_m": float(r.max()),
            "faces": int(len(m.faces)), "watertight": bool(m.is_watertight), "radius_profile": prof}


def main():
    os.makedirs(OUT, exist_ok=True)
    root, links, joints = load()
    n_spheres_total = len(root.findall(".//collision/geometry/sphere"))
    per_wheel = {}
    for w in WHEELS:
        h, R = wheel_model(links, joints, w)
        per_wheel[w] = {
            "n_rollers": len(R), "spheres_per_roller": sorted({len(r["collision_spheres"]) for r in R}),
            "inclination_deg": [round(r["inclination_to_wheel_plane_deg"], 4) for r in R],
            "signed_angle_to_rim_tangent_deg": [round(r["signed_angle_to_rim_tangent_deg"], 3) for r in R],
            "joint_types": sorted({r["joint_type"] for r in R}),
            "joint_limits": sorted({json.dumps(r["joint_limits"]) for r in R}),
            "hub_collisions": h["collision_elements"],
            "roller_non_sphere_collisions": sorted({t for r in R for t in r["collision_other"]}),
            "outermost_to_axle_mm": [min(s["outermost_to_axle_m"] for r in R for s in r["collision_spheres"]) * 1e3,
                                     max(s["outermost_to_axle_m"] for r in R for s in r["collision_spheres"]) * 1e3],
        }
    hub, rollers = wheel_model(links, joints, WHEEL)
    spheres = [s for r in rollers for s in r["collision_spheres"]]
    outer = np.array([s["outermost_to_axle_m"] for s in spheres])
    other_links = {n: [c.find("geometry")[0].tag for c in l.findall("collision")] for n, l in links.items()
                   if "_roller_" not in n and not n.endswith("_wheel")}
    mesh = roller_mesh_info()
    data = {
        "source": os.path.relpath(URDF, ROOT), "frame": f"{WHEEL}_wheel link frame (origin on the axle, axle = +y)",
        "wheel_radius_m": WHEEL_RADIUS,
        "wheel_radius_source": "robots/own_mecanum.py WHEEL_RADIUS (= mpc.params.from_urdf R = max sphere outermost "
                               "distance)",
        "hub": hub, "n_rollers": len(rollers), "rollers": rollers, "roller_mesh": mesh,
        "sphere_envelope": {"outermost_to_axle_min_m": float(outer.min()), "outermost_to_axle_max_m": float(outer.max()),
                            "deviation_from_wheel_radius_mm": [float((outer.min() - WHEEL_RADIUS) * 1e3),
                                                               float((outer.max() - WHEEL_RADIUS) * 1e3)]},
        "all_wheels": per_wheel, "n_sphere_collisions_in_urdf": n_spheres_total,
        "other_links_collisions": other_links,
    }
    with open(os.path.join(OUT, "wheel_geometry.json"), "w") as f:
        json.dump(data, f, indent=2)
    with open(os.path.join(OUT, "wheel_rollers.csv"), "w", newline="") as f:
        w = csv.writer(f)
        w.writerow(["roller", "center_x_m", "center_y_m", "center_z_m", "center_to_axle_m", "axis_x", "axis_y", "axis_z",
                    "inclination_to_wheel_plane_deg", "signed_angle_to_rim_tangent_deg", "joint_type", "joint_limits",
                    "n_spheres"])
        for r in rollers:
            w.writerow([r["index"], *[f"{v:.6f}" for v in r["center_m"]], f"{r['center_to_axle_m']:.6f}",
                        *[f"{v:.6f}" for v in r["axis"]], f"{r['inclination_to_wheel_plane_deg']:.4f}",
                        f"{r['signed_angle_to_rim_tangent_deg']:.4f}", r["joint_type"],
                        "none" if r["joint_limits"] is None else json.dumps(r["joint_limits"]),
                        len(r["collision_spheres"])])
    with open(os.path.join(OUT, "wheel_spheres.csv"), "w", newline="") as f:
        w = csv.writer(f)
        w.writerow(["roller", "sphere", "s_along_roller_m", "center_x_m", "center_y_m", "center_z_m", "radius_m",
                    "center_to_axle_m", "outermost_to_axle_m", "outermost_minus_wheel_radius_mm"])
        for s in spheres:
            w.writerow([s["roller"], s["sphere"], f"{s['s_along_roller_m']:.5f}", *[f"{v:.6f}" for v in s["center_m"]],
                        f"{s['radius_m']:.8f}", f"{s['center_to_axle_m']:.6f}", f"{s['outermost_to_axle_m']:.6f}",
                        f"{(s['outermost_to_axle_m'] - WHEEL_RADIUS) * 1e3:+.4f}"])

    # the check table: thesis text vs URDF
    inc = np.array([r["inclination_to_wheel_plane_deg"] for r in rollers])
    pw = per_wheel
    all_inc = np.concatenate([pw[w]["inclination_deg"] for w in WHEELS])
    sgn = {w: sorted({round(np.sign(v)) for v in pw[w]["signed_angle_to_rim_tangent_deg"]}) for w in WHEELS}
    radii = sorted({round(s["radius_m"] * 1e3, 3) for s in spheres})

    def per(key):
        return ", ".join(f"{w}: {pw[w][key]}" for w in WHEELS)

    sgn_s = ", ".join(f"{w} {sgn[w][0]:+d}" for w in WHEELS)
    s_list = ", ".join(f"{s['s_along_roller_m'] * 1e3:+.2f}" for s in rollers[0]["collision_spheres"])
    hub_s = ", ".join(f"{w}: {len(pw[w]['hub_collisions'])}" for w in WHEELS)
    lines = [
        "# Task B1: thesis Sec. 3.3 vs robot_measured.urdf", "",
        f"Source: `{data['source']}`. {n_spheres_total} `<sphere>` collisions in the file "
        f"(= {len(WHEELS)} wheels × {pw[WHEEL]['n_rollers']} rollers × {pw[WHEEL]['spheres_per_roller'][0]} spheres). "
        f"Geometry of one wheel ({WHEEL}) in its link frame (axle = +y) in `wheel_geometry.json`, "
        "`wheel_rollers.csv`, `wheel_spheres.csv`.", "",
        "| thesis text | URDF value (all four wheels) | agrees |", "|---|---|---|",
        f"| nine rollers per wheel | {per('n_rollers')} | "
        f"{'yes' if all(pw[w]['n_rollers'] == 9 for w in WHEELS) else 'NO'} |",
        f"| rollers inclined at 45° | angle between roller axis and wheel plane {all_inc.min():.4f}–{all_inc.max():.4f}° "
        f"(= angle to the axle {90 - all_inc.max():.4f}–{90 - all_inc.min():.4f}°); every roller axis lies in the rim's "
        f"tangent plane (abs(axis · radial) ≤ {max(abs(r['axis_dot_radial']) for r in rollers):.1e}); sign of the "
        f"inclination per wheel: {sgn_s} | "
        f"{'yes' if np.allclose(all_inc, 45.0, atol=0.01) else 'NO'} |",
        f"| every roller a separate rigid body on a passive revolute joint without limits | each roller its own "
        f"`<link>`; joint type {', '.join(sorted({t for w in WHEELS for t in pw[w]['joint_types']}))} (URDF: revolute "
        f"without limits), `<limit>` elements: {'none' if all(pw[w]['joint_limits'] == ['null'] for w in WHEELS) else 'PRESENT'}; "
        f"damping {rollers[0]['joint_damping_Nms_per_rad']:g} N m s/rad (URDF `<dynamics>`; the env sets the same "
        "value as an implicit actuator damping, ROLLER_DAMPING); no drive | "
        f"{'yes' if all(pw[w]['joint_types'] == ['continuous'] and pw[w]['joint_limits'] == ['null'] for w in WHEELS) else 'NO'} |",
        f"| six collision spheres per roller, along its longitudinal axis | "
        f"{per('spheres_per_roller')}; centres on the roller axis at s = "
        f"{s_list} mm (spacing "
        f"{abs(rollers[0]['collision_spheres'][1]['s_along_roller_m'] - rollers[0]['collision_spheres'][0]['s_along_roller_m']) * 1e3:.2f} mm); "
        f"radii {', '.join(f'{r:.3f}' for r in radii)} mm; no other collision geometry on the rollers "
        f"({pw[WHEEL]['roller_non_sphere_collisions'] or 'none'}) | "
        f"{'yes' if all(pw[w]['spheres_per_roller'] == [6] for w in WHEELS) else 'NO'} |",
        f"| radii set to maintain contact with the outer cylindrical envelope of the wheel | outermost point of every "
        f"sphere {outer.min() * 1e3:.4f}–{outer.max() * 1e3:.4f} mm from the axle; wheel radius (WHEEL_RADIUS) "
        f"{WHEEL_RADIUS * 1e3:.2f} mm; deviation {data['sphere_envelope']['deviation_from_wheel_radius_mm'][0]:+.4f} to "
        f"{data['sphere_envelope']['deviation_from_wheel_radius_mm'][1]:+.4f} mm (all wheels: "
        f"{min(pw[w]['outermost_to_axle_mm'][0] for w in WHEELS):.4f}–{max(pw[w]['outermost_to_axle_mm'][1] for w in WHEELS):.4f} mm) | "
        f"{'yes' if np.abs(outer - WHEEL_RADIUS).max() < 1e-4 else 'NO'} |",
        f"| the central hub has no collision geometry | `<collision>` elements of the hub links: "
        f"{hub_s}; the hub has only a visual cylinder "
        f"(r = {hub['visual_radius_m'] * 1e3:.1f} mm, width {hub['visual_length_m'] * 1e3:.1f} mm) | "
        f"{'yes' if all(not pw[w]['hub_collisions'] for w in WHEELS) else 'NO'} |",
        "",
        "Further facts (not claims of the text):", "",
        f"- Roller centres are {rollers[0]['center_to_axle_m'] * 1e3:.2f} mm from the axle; the hub's visual cylinder "
        f"(r = {hub['visual_radius_m'] * 1e3:.1f} mm) is "
        f"{(WHEEL_RADIUS - hub['visual_radius_m']) * 1e3:.2f} mm inside the rolling radius, so the hub cannot reach "
        "the ground even geometrically.",
    ]
    if mesh:
        lines += [
            f"- Roller visual mesh (`roller.stl`): length {mesh['length_m'] * 1e3:.2f} mm, largest radius "
            f"{mesh['max_radius_m'] * 1e3:.3f} mm (mid), radius at the ends "
            f"{mesh['radius_profile'][-1]['mesh_radius_m'] * 1e3:.3f} mm. The end spheres are centred on the mesh ends "
            f"(s = ±{rollers[0]['collision_spheres'][-1]['s_along_roller_m'] * 1e3:.2f} mm) and reach "
            f"{rollers[0]['collision_spheres'][-1]['radius_m'] * 1e3:.2f} mm beyond them along the roller axis. Sphere "
            "radius vs the mesh's radius at the sphere centre (linear between the mesh's vertex rings): " + ", ".join(
                f"s = {p['s_m'] * 1e3:+.2f} mm: sphere {sp['radius_m'] * 1e3:.3f} / mesh {p['mesh_radius_m'] * 1e3:.3f} mm"
                for p, sp in zip(mesh["radius_profile"], rollers[0]["collision_spheres"]))
            + f"; largest difference {max(abs(p['mesh_radius_m'] - sp['radius_m']) for p, sp in zip(mesh['radius_profile'], rollers[0]['collision_spheres'])) * 1e3:.3f} mm"
            + ".",
        ]
    lines += [
        f"- Other collision geometry in the file: " + ", ".join(f"`{n}`: {v}" for n, v in other_links.items()) +
        " (the chassis; self-collisions are disabled in MECANUM_CFG).",
        f"- Roller masses in robot_measured.urdf: {float(links[rollers[0]['link']].find('inertial/mass').get('value')) * 1e3:.3f} g "
        "each (the weighed wheel mass split over hub and rollers; `assets/robots/own_mecanum/wheel_geometry.json`, "
        "written by the generator, still lists the generator's 5 g).",
    ]
    with open(os.path.join(OUT, "wheel_check.md"), "w") as f:
        f.write("\n".join(lines) + "\n")
    print("\n".join(lines))


if __name__ == "__main__":
    main()

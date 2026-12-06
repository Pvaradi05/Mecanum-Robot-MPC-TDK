"""Thesis pictures of the robot model (handoff 5, Tasks B2 and D), rendered with Isaac Sim (RTX) from the geometry of
assets/robots/own_mecanum/robot_measured.urdf: the visual meshes (chassis_visual.stl, roller.stl), the hub's visual
cylinder and the roller collision spheres, all placed with the URDF's joint and element poses (nothing redrawn).
The URDF is parsed here and built into a plain USD stage (no physics, the robot model files are not changed); the
colours are the URDF's <material> colours, set in this script only.

Views (--views, each a PNG <name>.png in --out_dir, white background, no text):
  wheel_front        front_left wheel standing on the ground, seen along the axle from outside (orthographic)
  wheel_oblique      the same wheel, camera at 30 deg to the axle, 10 deg elevation (orthographic)
  roller_spheres     roller 00 alone, semi-transparent, its 6 collision spheres solid; side view perpendicular to its
                     axis (orthographic)
  wheel_all_spheres  the wheel as in wheel_oblique, rollers semi-transparent, all 54 spheres solid
  robot_persp        the whole robot on the ground, front-left, 30 deg elevation (perspective, 50 mm lens)
  robot_top          top view (orthographic)
  robot_side         side view from the right (-y) (orthographic)

    python scripts/tools/render_urdf_geometry.py --out_dir results/thesis/07_figures --headless --enable_cameras
"""

import argparse
import json
import os

from isaaclab.app import AppLauncher

VIEWS = ["wheel_front", "wheel_oblique", "roller_spheres", "wheel_all_spheres", "robot_persp", "robot_top", "robot_side"]
parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
parser.add_argument("--views", nargs="+", default=VIEWS, choices=VIEWS)
parser.add_argument("--out_dir", required=True)
parser.add_argument("--width", type=int, default=3200)
parser.add_argument("--spp", type=int, default=256, help="path-tracing samples per pixel")
parser.add_argument("--roller_opacity", type=float, default=0.3)
parser.add_argument("--light_scale", type=float, default=0.55, help="scales both lights (calibration of the exposure)")
AppLauncher.add_app_launcher_args(parser)
args_cli = parser.parse_args()
args_cli.enable_cameras = True
simulation_app = AppLauncher(args_cli).app

import time  # noqa: E402
import xml.etree.ElementTree as ET  # noqa: E402

import carb  # noqa: E402
import numpy as np  # noqa: E402
import omni.replicator.core as rep  # noqa: E402
import omni.usd  # noqa: E402
import trimesh  # noqa: E402
from PIL import Image  # noqa: E402
from pxr import Gf, Sdf, UsdGeom, UsdLux, UsdShade, Vt  # noqa: E402

ROOT = os.path.abspath(os.path.join(os.path.dirname(__file__), "..", ".."))
URDF = os.path.join(ROOT, "assets", "robots", "own_mecanum", "robot_measured.urdf")
MESHES = os.path.dirname(URDF)
WHEEL = "front_left"
SPHERE_COLOR = (0.05, 0.35, 0.80)  # contrasting with the orange rollers
GROUND_COLOR = (0.93, 0.93, 0.93)
BG = np.array([255, 255, 255], dtype=np.float64)


# ---------------------------------------------------------------- URDF
def rpy_matrix(r, p, y):
    cr, sr, cp, sp, cy, sy = np.cos(r), np.sin(r), np.cos(p), np.sin(p), np.cos(y), np.sin(y)
    return (np.array([[cy, -sy, 0], [sy, cy, 0], [0, 0, 1]]) @ np.array([[cp, 0, sp], [0, 1, 0], [-sp, 0, cp]])
            @ np.array([[1, 0, 0], [0, cr, -sr], [0, sr, cr]]))


def pose(el):
    """4x4 of an element's <origin> (identity if none)."""
    T = np.eye(4)
    o = el.find("origin") if el is not None else None
    if o is not None:
        T[:3, 3] = [float(v) for v in o.get("xyz", "0 0 0").split()]
        T[:3, :3] = rpy_matrix(*[float(v) for v in o.get("rpy", "0 0 0").split()])
    return T


root = ET.parse(URDF).getroot()
LINKS = {l.get("name"): l for l in root.findall("link")}
JOINT_OF = {j.find("child").get("link"): j for j in root.findall("joint")}
MATERIALS = {m.get("name"): tuple(float(v) for v in m.find("color").get("rgba").split()[:3])
             for m in root.findall("material")}


def link_pose(name):
    """Pose of a link in base_link (all joints at 0)."""
    T = np.eye(4)
    while name in JOINT_OF:
        j = JOINT_OF[name]
        T = pose(j) @ T
        name = j.find("parent").get("link")
    return T


# ---------------------------------------------------------------- USD helpers
ctx = omni.usd.get_context()
ctx.new_stage()
stage = ctx.get_stage()
UsdGeom.SetStageUpAxis(stage, UsdGeom.Tokens.z)
UsdGeom.SetStageMetersPerUnit(stage, 1.0)
_mats = {}


def material(name, color, opacity=1.0, roughness=0.55):
    key = (name, opacity)
    if key in _mats:
        return _mats[key]
    path = f"/World/Looks/{name}_{int(round(opacity * 100))}"
    mat = UsdShade.Material.Define(stage, path)
    sh = UsdShade.Shader.Define(stage, path + "/Shader")
    if opacity < 1.0:
        # see-through: OmniPBR with (fractional) cutout opacity; RTX renders a UsdPreviewSurface's opacity as a grey
        # refracting shell instead
        sh.SetSourceAsset("OmniPBR.mdl", "mdl")
        sh.SetSourceAssetSubIdentifier("OmniPBR", "mdl")
        sh.CreateImplementationSourceAttr(UsdShade.Tokens.sourceAsset)
        sh.CreateInput("diffuse_color_constant", Sdf.ValueTypeNames.Color3f).Set(Gf.Vec3f(*color))
        sh.CreateInput("reflection_roughness_constant", Sdf.ValueTypeNames.Float).Set(roughness)
        sh.CreateInput("metallic_constant", Sdf.ValueTypeNames.Float).Set(0.0)
        sh.CreateInput("enable_opacity", Sdf.ValueTypeNames.Bool).Set(True)
        sh.CreateInput("opacity_constant", Sdf.ValueTypeNames.Float).Set(opacity)
        sh.CreateInput("opacity_mode", Sdf.ValueTypeNames.Int).Set(0)
        for out in ("surface", "displacement", "volume"):
            getattr(mat, f"Create{out.capitalize()}Output")("mdl").ConnectToSource(sh.ConnectableAPI(), "out")
        _mats[key] = mat
        return mat
    sh.CreateIdAttr("UsdPreviewSurface")
    sh.CreateInput("diffuseColor", Sdf.ValueTypeNames.Color3f).Set(Gf.Vec3f(*color))
    sh.CreateInput("roughness", Sdf.ValueTypeNames.Float).Set(roughness)
    sh.CreateInput("metallic", Sdf.ValueTypeNames.Float).Set(0.0)
    sh.CreateInput("opacity", Sdf.ValueTypeNames.Float).Set(opacity)
    mat.CreateSurfaceOutput().ConnectToSource(sh.ConnectableAPI(), "surface")
    _mats[key] = mat
    return mat


def bind(prim, mat):
    UsdShade.MaterialBindingAPI.Apply(prim).Bind(mat)


def set_xform(prim, T):
    xf = UsdGeom.Xformable(prim)
    xf.ClearXformOpOrder()
    xf.AddTransformOp().Set(Gf.Matrix4d(*T.T.flatten().tolist()))  # USD: row vectors


_mesh_cache = {}


def stl(path):
    if path not in _mesh_cache:
        t0 = time.perf_counter()
        m = trimesh.load(path)
        if len(m.faces) < 20000:  # the roller: split at sharp edges, smooth normals elsewhere
            m = m.smooth_shaded  # (the chassis scan mesh, 233k faces, is fine as it is and slow to process)
        print(f"[render] mesh {os.path.basename(path)}: {len(m.faces)} faces, {time.perf_counter() - t0:.1f} s",
              flush=True)
        _mesh_cache[path] = (np.asarray(m.vertices), np.asarray(m.faces), np.asarray(m.vertex_normals))
    return _mesh_cache[path]


def add_mesh(path, file, T, mat, vfn=None):
    v, f, n = vfn if vfn is not None else stl(os.path.join(MESHES, file))
    mesh = UsdGeom.Mesh.Define(stage, path)
    mesh.CreatePointsAttr(Vt.Vec3fArray.FromNumpy(v.astype(np.float32)))
    mesh.CreateFaceVertexCountsAttr(Vt.IntArray.FromNumpy(np.full(len(f), 3, dtype=np.int32)))
    mesh.CreateFaceVertexIndicesAttr(Vt.IntArray.FromNumpy(f.astype(np.int32).ravel()))
    mesh.CreateNormalsAttr(Vt.Vec3fArray.FromNumpy(n.astype(np.float32)))
    mesh.SetNormalsInterpolation(UsdGeom.Tokens.vertex)
    mesh.CreateSubdivisionSchemeAttr(UsdGeom.Tokens.none)
    set_xform(mesh.GetPrim(), T)
    bind(mesh.GetPrim(), mat)
    return mesh


def add_visual(path, link, T_link, mat_override=None):
    """The link's <visual> elements at T_link (the link's pose in the parent group)."""
    for k, vis in enumerate(LINKS[link].findall("visual")):
        g = vis.find("geometry")[0]
        color = MATERIALS[vis.find("material").get("name")]
        mat = mat_override or material(vis.find("material").get("name"), color)
        T = T_link @ pose(vis)
        p = f"{path}/vis{k}"
        if g.tag == "mesh":
            add_mesh(p, g.get("filename"), T, mat)
        elif g.tag == "cylinder":
            # the URDF cylinder (along z, turned by the visual's origin) as a finely tessellated mesh: RTX draws a
            # UsdGeom.Cylinder with only ~10 sides
            c = trimesh.creation.cylinder(radius=float(g.get("radius")), height=float(g.get("length")), sections=256)
            c = c.smooth_shaded
            add_mesh(p, None, T, mat, (np.asarray(c.vertices), np.asarray(c.faces), np.asarray(c.vertex_normals)))
        else:
            raise ValueError(g.tag)


def add_spheres(path, link, T_link, mat):
    n = 0
    for col in LINKS[link].findall("collision"):
        g = col.find("geometry")[0]
        if g.tag != "sphere":
            continue
        # a fine icosphere of the URDF radius (RTX tessellates a UsdGeom.Sphere coarsely)
        ico = trimesh.creation.icosphere(subdivisions=5, radius=float(g.get("radius")))
        add_mesh(f"{path}/sph{n}", None, T_link @ pose(col), mat,
                 (np.asarray(ico.vertices), np.asarray(ico.faces), np.asarray(ico.vertex_normals)))
        n += 1
    return n


def rollers_of(wheel):
    return sorted(n for n in LINKS if n.startswith(f"{wheel}_roller_"))


# ---------------------------------------------------------------- scene groups
R_WHEEL = 0.03028  # robots/own_mecanum.py WHEEL_RADIUS (rolling radius = sphere envelope, wheel_check.md)
WHEEL_Z = float(JOINT_OF[f"{WHEEL}_wheel"].find("origin").get("xyz").split()[2])
BASE_H = R_WHEEL - WHEEL_Z  # base_link height when the wheels stand on the ground (z = 0)
SEP = 5.0  # groups are this far apart so that one never shows in another's frame or shadow

T_wheel_world = np.eye(4)
T_wheel_world[:3, 3] = [0.0, 0.0, R_WHEEL]  # wheel group at x = 0, axle along y, lowest roller on z = 0


def build_wheel(group, transparent, spheres):
    UsdGeom.Xform.Define(stage, group)
    add_visual(f"{group}/hub", f"{WHEEL}_wheel", T_wheel_world)
    rmat = material("roller", MATERIALS["roller"], args_cli.roller_opacity if transparent else 1.0)
    smat = material("sphere", SPHERE_COLOR)
    T_w = link_pose(f"{WHEEL}_wheel")
    for name in rollers_of(WHEEL):
        T = T_wheel_world @ np.linalg.inv(T_w) @ link_pose(name)
        add_visual(f"{group}/{name}", name, T, rmat)
        if spheres:
            add_spheres(f"{group}/{name}_col", name, T, smat)


build_wheel("/World/wheel", False, False)
build_wheel("/World/wheel_sph", True, True)

# roller 00 alone, in its own frame (axis = x), lifted off the ground
T_roller = np.eye(4)
T_roller[:3, 3] = [0.0, 2 * SEP, 1.0]
UsdGeom.Xform.Define(stage, "/World/roller")
rname = rollers_of(WHEEL)[0]
UsdGeom.Xform.Define(stage, "/World/roller/mesh")  # Xforms, so that each can be hidden on its own
UsdGeom.Xform.Define(stage, "/World/roller/col")
add_visual("/World/roller/mesh", rname, T_roller)  # solid; made see-through by compositing (see the render loop)
add_spheres("/World/roller/col", rname, T_roller, material("sphere", SPHERE_COLOR))

# whole robot, base_link at (SEP, 0, BASE_H)
T_base = np.eye(4)
T_base[:3, 3] = [SEP, 0.0, BASE_H]
UsdGeom.Xform.Define(stage, "/World/robot")
for name in LINKS:
    if LINKS[name].find("visual") is not None:
        add_visual(f"/World/robot/{name}", name, T_base @ link_pose(name))

# ground: a thin light slab whose top is z = 0
ground = UsdGeom.Cube.Define(stage, "/World/ground")
ground.CreateSizeAttr(1.0)
gx = UsdGeom.Xformable(ground.GetPrim())
gx.AddTranslateOp().Set(Gf.Vec3d(0.0, 0.0, -0.005))
gx.AddScaleOp().Set(Gf.Vec3f(40.0, 40.0, 0.01))
bind(ground.GetPrim(), material("ground", GROUND_COLOR, roughness=0.8))

# lights: an even dome (soft fill) and a broad distant key light (soft shadows)
dome = UsdLux.DomeLight.Define(stage, "/World/dome")
dome.CreateIntensityAttr(900.0 * args_cli.light_scale)
dome.CreateColorAttr(Gf.Vec3f(1.0, 1.0, 1.0))
key = UsdLux.DistantLight.Define(stage, "/World/key")
key.CreateIntensityAttr(1500.0 * args_cli.light_scale)
key.CreateAngleAttr(25.0)  # a large angular size: soft shadow edges
kx = UsdGeom.Xformable(key.GetPrim())
kx.AddRotateXYZOp().Set(Gf.Vec3f(35.0, 0.0, -30.0))

# ---------------------------------------------------------------- cameras
def look_at_matrix(eye, target, up=(0.0, 0.0, 1.0)):
    """Camera-to-world (USD camera looks along -z, y up)."""
    eye, target, up = map(lambda a: np.asarray(a, float), (eye, target, up))
    f = target - eye
    f /= np.linalg.norm(f)
    if abs(f @ up) > 0.999:
        up = np.array([0.0, 1.0, 0.0])
    r = np.cross(f, up)
    r /= np.linalg.norm(r)
    u = np.cross(r, f)
    T = np.eye(4)
    T[:3, 0], T[:3, 1], T[:3, 2], T[:3, 3] = r, u, -f, eye
    return T


def camera(name, eye, target, width_m=None, focal_mm=None, aspect=0.75, up=(0.0, 0.0, 1.0)):
    """Orthographic (width_m: horizontal extent [m]) or perspective (focal_mm, 36 mm-wide film)."""
    cam = UsdGeom.Camera.Define(stage, f"/World/cams/{name}")
    set_xform(cam.GetPrim(), look_at_matrix(eye, target, up))
    cam.CreateClippingRangeAttr(Gf.Vec2f(0.001, 100.0))
    if width_m is not None:
        cam.CreateProjectionAttr(UsdGeom.Tokens.orthographic)
        # USD: orthographic apertures are in tenths of a scene unit
        cam.CreateHorizontalApertureAttr(width_m * 10.0)
        cam.CreateVerticalApertureAttr(width_m * aspect * 10.0)
    else:
        cam.CreateProjectionAttr(UsdGeom.Tokens.perspective)
        cam.CreateFocalLengthAttr(focal_mm)
        cam.CreateHorizontalApertureAttr(36.0)
        cam.CreateVerticalApertureAttr(36.0 * aspect)
    info = {"projection": "orthographic" if width_m is not None else "perspective",
            "eye_m": [round(float(v), 5) for v in eye], "look_at_m": [round(float(v), 5) for v in target],
            "up": list(up)}
    if width_m is not None:
        info.update(ortho_width_m=width_m, ortho_height_m=round(width_m * aspect, 5))
    else:
        info.update(focal_length_mm=focal_mm, horizontal_aperture_mm=36.0,
                    horizontal_fov_deg=round(float(np.degrees(2 * np.arctan(18.0 / focal_mm))), 3))
    return cam.GetPath().pathString, info


def dir_from(azim_deg, elev_deg):
    """Unit vector from the target to the camera: azimuth from +x towards +y, elevation above the ground."""
    a, e = np.radians(azim_deg), np.radians(elev_deg)
    return np.array([np.cos(e) * np.cos(a), np.cos(e) * np.sin(a), np.sin(e)])


wc = np.array([0.0, 0.0, R_WHEEL])  # wheel centre
rc = T_roller[:3, 3]
bc = np.array([SEP, 0.0, BASE_H - 0.01])  # about the robot's middle
# view: (groups shown, camera args, aspect, ground slab size [m]: smaller than the camera distance, so that the camera
# is never inside the slab)
VIEW_DEF = {
    # outside of the front_left wheel is +y: look along -y; ground visible as the slab's edge
    "wheel_front": (["/World/wheel", "/World/ground"], dict(eye=wc + 0.5 * dir_from(90, 0), target=wc, width_m=0.085), 0.8, 0.3),
    "wheel_oblique": (["/World/wheel", "/World/ground"], dict(eye=wc + 0.5 * dir_from(60, 10), target=wc, width_m=0.095), 0.8,
                      40.0),
    "roller_spheres": (["/World/roller"], dict(eye=rc + 0.5 * np.array([0.0, -1.0, 0.0]), target=rc, width_m=0.045), 0.5, 0.3),
    "wheel_all_spheres": (["/World/wheel_sph", "/World/ground"], dict(eye=wc + 0.5 * dir_from(60, 10), target=wc,
                                                                      width_m=0.095), 0.8, 40.0),
    "robot_persp": (["/World/robot", "/World/ground"], dict(eye=bc + 1.45 * dir_from(45, 30), target=bc, focal_mm=85.0), 0.7, 40.0),
    "robot_top": (["/World/robot", "/World/ground"], dict(eye=bc + np.array([0, 0, 2.0]), target=bc, width_m=0.40,
                                                          up=(1.0, 0.0, 0.0)), 1.0, 40.0),
    "robot_side": (["/World/robot", "/World/ground"], dict(eye=bc + 2.0 * np.array([0.0, -1.0, 0.0]), target=bc, width_m=0.36), 0.5, 2.0),
}
GROUPS = ["/World/wheel", "/World/wheel_sph", "/World/roller", "/World/robot", "/World/ground"]

print("[render] stage built", flush=True)
# ---------------------------------------------------------------- render
settings = carb.settings.get_settings()
settings.set("/rtx/rendermode", "PathTracing")
settings.set("/rtx/pathtracing/spp", 16)
settings.set("/rtx/pathtracing/totalSpp", args_cli.spp)
settings.set("/rtx/pathtracing/optixDenoiser/enabled", True)
settings.set("/rtx/pathtracing/fractionalCutoutOpacity", True)  # opacity < 1: see-through, not a binary cutout
settings.set("/rtx/raytracing/fractionalCutoutOpacity", True)
settings.set("/rtx/post/backgroundZeroAlpha/enabled", True)
settings.set("/rtx/post/backgroundZeroAlpha/outputAlphaInComposite", True)
settings.set("/rtx/post/tonemap/op", 1)  # linear: the colours keep their ratios (no highlight compression)
settings.set("/rtx/post/histogram/enabled", False)  # no auto exposure: the same brightness in every view

os.makedirs(args_cli.out_dir, exist_ok=True)
meta = {}
for name in args_cli.views:
    shown, cargs, aspect, gsize = VIEW_DEF[name]
    gx.GetOrderedXformOps()[0].Set(Gf.Vec3d(float(cargs["target"][0]), float(cargs["target"][1]), -0.005))
    gx.GetOrderedXformOps()[1].Set(Gf.Vec3f(gsize, gsize, 0.01))
    for g in GROUPS:
        im = UsdGeom.Imageable(stage.GetPrimAtPath(g))
        im.MakeVisible() if g in shown else im.MakeInvisible()
    cam_path, info = camera(name, aspect=aspect, **cargs)
    h = int(round(args_cli.width * aspect))
    rp = rep.create.render_product(cam_path, (args_cli.width, h))
    ann = rep.AnnotatorRegistry.get_annotator("rgb")
    ann.attach([rp])
    ann_d = rep.AnnotatorRegistry.get_annotator("distance_to_image_plane")
    ann_d.attach([rp])
    print(f"[render] {name}: rendering", flush=True)

    def grab():
        # path tracing accumulates spp/16 frames of 16 samples; more frames than that, so the image is converged
        for _ in range(args_cli.spp // 16 + 30):
            simulation_app.update()
        img = np.asarray(ann.get_data())
        depth = np.asarray(ann_d.get_data(), dtype=np.float64)
        bgm = ~np.isfinite(depth) | (depth <= 0.0) | (depth > 50.0)  # no geometry hit: the dome light's background
        return img[..., :3].astype(np.float64), img[..., 3:4].astype(np.float64) / 255.0, bgm

    if name == "roller_spheres":
        # the solid spheres, then the solid roller mesh, rendered alone with the same camera; composited: the spheres,
        # the roller over them as a --roller_opacity tint, and the roller's silhouette as a 0.15 mm line
        mesh_im = UsdGeom.Imageable(stage.GetPrimAtPath("/World/roller/mesh"))
        col_im = UsdGeom.Imageable(stage.GetPrimAtPath("/World/roller/col"))
        mesh_im.MakeInvisible()
        rgb_s, a, bg_s = grab()
        mesh_im.MakeVisible()
        col_im.MakeInvisible()
        rgb_r, _, bg_r = grab()
        col_im.MakeVisible()
        out = np.where(bg_s[..., None], BG, rgb_s)
        m = ~bg_r
        op = args_cli.roller_opacity
        out[m] = (1.0 - op) * out[m] + op * rgb_r[m]
        lw = max(1, int(round(0.00015 / cargs["width_m"] * args_cli.width)))
        er = m.copy()  # erosion by lw px (4-neighbourhood, numpy only)
        for _ in range(lw):
            er[1:, :] &= er[:-1, :].copy(); er[:-1, :] &= er[1:, :].copy()  # noqa: E702
            er[:, 1:] &= er[:, :-1].copy(); er[:, :-1] &= er[:, 1:].copy()  # noqa: E702
        edge = m & ~er
        out[edge] = 0.6 * np.array(MATERIALS["roller"]) * 255.0
        bg = bg_s & bg_r
        out = out.round().clip(0, 255).astype(np.uint8)
        info.update(composite=f"spheres + roller mesh at opacity {op:g} + roller silhouette ({lw} px)")
    else:
        rgb, a, bg = grab()
        out = np.where(bg[..., None], BG, rgb).round().clip(0, 255).astype(np.uint8)  # background -> white
    path = os.path.join(args_cli.out_dir, f"{name}.png")
    Image.fromarray(out).save(path)
    ann.detach()
    ann_d.detach()
    rp.destroy()
    info.update(resolution_px=[args_cli.width, h], groups=[g.split("/")[-1] for g in shown],
                background_fraction=round(float(bg.mean()), 4), alpha_min=float(a.min()), alpha_max=float(a.max()),
                ground_slab_m=gsize)
    meta[name] = info
    print(f"[render] {path} {json.dumps(info)}", flush=True)

cam_json = os.path.join(args_cli.out_dir, "render_cameras.json")
if os.path.exists(cam_json):  # a re-render of some views: keep the other views' entries
    with open(cam_json) as f:
        meta = {**json.load(f)["views"], **meta}
with open(cam_json, "w") as f:
    json.dump({"source": os.path.relpath(URDF, ROOT), "renderer": "Isaac Sim RTX path tracing", "spp": args_cli.spp,
               "colors_rgb": {**MATERIALS, "sphere": SPHERE_COLOR, "ground": GROUND_COLOR},
               "roller_opacity_transparent_views": args_cli.roller_opacity, "views": meta}, f, indent=2)
simulation_app.close()

"""Static check of the roller orientation against thesis eq. 4.2 (handoff Task 0, item 6): for every wheel, the axis of
the roller that touches the ground (the lowest roller centre at wheel angle 0) in the body frame, compared with
gamma_1 = gamma_4 = [1, -1]/sqrt(2) and gamma_2 = gamma_3 = [1, 1]/sqrt(2). A roller axis is a line, so the sign of the
axis vector is irrelevant: |cos| = 1 means the same orientation.

    python experiments/thesis/facts_roller_geometry.py
"""
import os
import sys
import xml.etree.ElementTree as ET

import numpy as np

sys.path.insert(0, os.path.dirname(__file__))
import common  # noqa: E402
from mpc import params  # noqa: E402

GAMMA = {"front_left": [1, -1], "front_right": [1, 1], "rear_left": [1, 1], "rear_right": [1, -1]}

root = ET.parse(common.URDF).getroot()
joints = {j.find("child").get("link"): j for j in root.findall("joint")}


def origin(el):
    o = el.find("origin")
    if o is None:
        return np.zeros(3), np.eye(3)
    return (np.array([float(v) for v in o.get("xyz", "0 0 0").split()]),
            params._rpy([float(v) for v in o.get("rpy", "0 0 0").split()]))


def pose(link):
    if link == "base_link":
        return np.zeros(3), np.eye(3)
    j = joints[link]
    pt, pR = pose(j.find("parent").get("link"))
    t, R = origin(j)
    return pt + pR @ t, pR @ R


ok = True
for w in params.WHEELS:
    rollers = sorted(n for n in joints if n.startswith(f"{w}_roller_"))
    pos = []
    for r in rollers:
        t, R = pose(r)
        axis = R @ np.array([float(v) for v in joints[r].find("axis").get("xyz").split()])
        pos.append((t[2], t, axis / np.linalg.norm(axis), r))
    z, t, a, name = min(pos, key=lambda q: q[0])
    g = np.array(GAMMA[w], dtype=float) / np.sqrt(2)
    axy = a[:2] / np.linalg.norm(a[:2])
    c = abs(axy @ g)
    ok &= c > 0.999
    print(f"{w:12s} contact roller {name}: axis (body) {np.round(a, 4)}, |cos(axis, gamma)| = {c:.6f}, "
          f"tilt from the ground plane {np.degrees(np.arcsin(abs(a[2]))):.2f} deg")
print("roller orientation matches thesis eq. 4.2:", ok)

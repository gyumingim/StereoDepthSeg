"""compo2_20261129 shared helpers. Reads compo_20261129 (read only, its code imported unchanged); writes only runs/compo2_20261129."""
import json, sys
from pathlib import Path

import numpy as np

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE.parent / "compo"))
import common as C1  # noqa: E402  (old run paths/helpers; OUT = runs/compo_20261129, read only)

OUT1 = C1.OUT
OUT2 = C1.SCAN3D / "runs/compo2_20261129"
SEG = OUT1 / "seg2"
NAMES = json.loads((SEG / "seg.json").read_text())["names"]
HARD = {"chair_black", "cable"}
LIFT = json.loads((OUT1 / "obj/lift.json").read_text())
PLANES = json.loads((OUT1 / "planes/planes.json").read_text())["planes"]
VOX = 0.004
now, wjson, desk_kf, fused, img = C1.now, C1.wjson, C1.desk_kf, C1.fused, C1.img


def odir(nm):
    d = OUT2 / "obj" / nm; d.mkdir(parents=True, exist_ok=True); return d


def pts(nm):
    return dict(np.load(OUT1 / "obj" / nm / "points.npz"))


def plane(name):
    p = PLANES[name]; return np.array(p["n"]), float(p["d"])


def height(P, name):
    """height above plane (ba2 frame is y-down; planes.json normals have n.y > 0) -> positive above."""
    n, d = plane(name); return -(P @ n + d)


def gravity_frame(P):
    """rows = (a1, a2, up) world axes. up = -floor normal; yaw = min-area rectangle of P on the horizontal plane."""
    import cv2
    n, _ = plane("floor"); up = -n / np.linalg.norm(n)
    t = np.array([1.0, 0, 0]); e1 = t - up * (t @ up); e1 /= np.linalg.norm(e1); e2 = np.cross(up, e1)
    uv = np.stack([P @ e1, P @ e2], 1).astype(np.float32)
    (_, _), (_, _), ang = cv2.minAreaRect((uv * 1000).astype(np.float32))
    a = np.radians(ang); a1 = np.cos(a) * e1 + np.sin(a) * e2; a2 = np.cross(up, a1)
    return np.stack([a1, a2, up])


def load_mesh(p):
    import trimesh
    m = trimesh.load(p, process=False); return np.asarray(m.vertices, np.float64), np.asarray(m.faces, np.int64)


def save_mesh(p, V, F):
    import trimesh
    trimesh.Trimesh(V, F, process=False).export(p)

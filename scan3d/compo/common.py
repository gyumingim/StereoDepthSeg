"""compo_20261129 shared paths / helpers (compositional reconstruction prototype on 121801 desk area).
Reads only frozen 121801 inputs; writes only into runs/compo_20261129."""
import json, sys, time
from pathlib import Path

import cv2
import numpy as np

HOME = Path.home()
SCAN3D = HOME / "scanner/StereoDepthSeg-gsmap/scan3d"
V2 = SCAN3D / "runs/gsmap_20261125_121801_v2"
DUMP = V2 / "ba_partners2/run/dump_ba"
POSES_ALL = V2 / "ba_partners2/poses_all.npz"
FUSED = V2 / "ffsonly_ba2/fused"
GOLD = V2 / "eval2/ref/gold_ffs.npz"
BASE_GLB = V2 / "w9/f2/tex_121801_ffsonly2_w9.glb"
REC_IMG = next((V2 / "w1/ba3/cache/rec").iterdir())   # same photo source as gsm_rjudge photo
OUT = SCAN3D / "runs/compo_20261129"
CLICKS = OUT / "clicks.json"
KF_LO, KF_HI = 2539, 2652
sys.path.insert(0, str(SCAN3D / "gsmap"))


def now():
    return time.strftime("%F %T")


def cams():
    c = np.load(DUMP / "cams.npz")
    return c["kf"].astype(int), c["T"].astype(np.float64), c["Kr"].astype(np.float64), [int(v) for v in c["size"]], c


def desk_kf():
    kf, T, K, (W, H), c = cams()
    sel = [i for i, k in enumerate(kf) if KF_LO <= k <= KF_HI]
    return [int(kf[i]) for i in sel], {int(kf[i]): T[i] for i in sel}, K, W, H, sel


def img(k):
    return cv2.imread(str(DUMP / "img" / f"{k:05d}.png"))


def fused(k):
    d = np.load(FUSED / f"{k:05d}.npz"); Z = d["Z"].astype(np.float64); ok = (d["F"] == 1) & np.isfinite(Z) & (Z > 0.05) & (Z <= 4.0)
    return np.where(ok, Z, 0.0)


_gold = None


def gold(ci):
    """gold FFS depth (480x270, camera index ci in dump_ba order), 0 = none."""
    global _gold
    if _gold is None:
        _gold = np.load(GOLD)["Z"]
    Z = _gold[ci].astype(np.float64); return np.where(np.isfinite(Z) & (Z > 0.05) & (Z <= 4.0), Z, 0.0)


def lift(Z, K, T, mask=None, scale=1.0):
    """depth image -> world points (T = cam-to-world). scale = image downsample factor vs K."""
    H, W = Z.shape; Kx = K.copy(); Kx[:2] /= scale
    vv, uu = np.mgrid[0:H, 0:W]; m = Z > 0
    if mask is not None:
        m &= mask
    z = Z[m]; x = (uu[m] + 0.5 - Kx[0, 2]) / Kx[0, 0] * z; y = (vv[m] + 0.5 - Kx[1, 2]) / Kx[1, 1] * z
    P = np.stack([x, y, z], 1); return P @ T[:3, :3].T + T[:3, 3]


def project(X, K, T, W, H):
    Tw = np.linalg.inv(T); Pc = X @ Tw[:3, :3].T + Tw[:3, 3]; z = Pc[:, 2]
    u = Pc[:, 0] / np.maximum(z, 1e-9) * K[0, 0] + K[0, 2]; v = Pc[:, 1] / np.maximum(z, 1e-9) * K[1, 1] + K[1, 2]
    return u, v, z


def wjson(p, d):
    Path(p).parent.mkdir(parents=True, exist_ok=True); Path(p).write_text(json.dumps(d, indent=1, default=float))

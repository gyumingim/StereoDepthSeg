"""mvsa_20261205 shared helpers (MVSAnywhere / DA3 test on recording 121801). Inputs exactly as room1/r1_common.py:
  dump_ba/cams.npz (494 kf, T = cam->world BA2 OpenCV, Kr pinhole, 960x540 undistorted img/), FFS = ffsonly_ba3/fused (F == 1),
  MoGe-filled = realism inputs/fused_moge3br_vitg (c05b3r: F 1 = FFS, F 2 = cleaned MoGe-3 fill), BA2 sparse = w5/sparse.
Source-view rule (src_views): candidates = keyframes within +-30 kf-order positions; keep relative rotation (optical-axis angle) < 35 deg
  and baseline 3 cm .. 1.0 m; score = |log(b / 0.20 m)| + angle / 20 deg; greedy pick lowest score, skipping a candidate closer than
  3 cm to an already picked source (diversity); n = 7 (MVSAnywhere demo default). If fewer than n pass, relax to angle < 50 deg,
  baseline >= 1.5 cm, +-60 positions.
"""
import json
from pathlib import Path

import cv2
import numpy as np

HERE = Path(__file__).resolve().parent; S = HERE.parent
V2 = S / "runs/gsmap_20261125_121801_v2"; R = S / "runs/realism_20261129"; PL = R / "c05pl"
DUMP = V2 / "ba_partners2/run/dump_ba"; FFS = V2 / "ffsonly_ba3/fused"; SPARSE = V2 / "w5/sparse"
MOGEF = R / "inputs/fused_moge3br_vitg"
OUT = S / "runs/mvsa_20261205"
SITE = Path("/mnt/c/Users/a3162/scan3d_handoff/site")
WHITE = [625, 1618, 819, 3299]


def cams():
    c = np.load(DUMP / "cams.npz")
    W, H = [int(v) for v in c["size"]]
    mx, my = cv2.initUndistortRectifyMap(c["K"], c["dist"], None, c["Kr"], (W, H), cv2.CV_32FC1)
    vm = cv2.erode(((mx >= 0) & (mx <= W - 1) & (my >= 0) & (my <= H - 1)).astype(np.uint8), np.ones((7, 7), np.uint8)).astype(bool)
    return c["kf"].astype(int), c["T"].astype(np.float64), c["Kr"].astype(np.float64), W, H, vm


def rgb(i):
    return cv2.cvtColor(cv2.imread(str(DUMP / "img" / f"{i:05d}.png")), cv2.COLOR_BGR2RGB)


def src_views(ci, T, n=7):
    def pick(rad, amax, bmin, bmax):
        C0 = T[ci][:3, 3]; z0 = T[ci][:3, 2]; cand = []
        for cj in range(max(0, ci - rad), min(len(T), ci + rad + 1)):
            if cj == ci:
                continue
            b = float(np.linalg.norm(T[cj][:3, 3] - C0)); ang = float(np.degrees(np.arccos(np.clip(T[cj][:3, 2] @ z0, -1, 1))))
            if ang < amax and bmin <= b <= bmax:
                cand.append((abs(np.log(b / 0.20)) + ang / 20.0, cj))
        cand.sort(); out = []
        for _, cj in cand:
            if all(np.linalg.norm(T[cj][:3, 3] - T[ck][:3, 3]) >= 0.03 for ck in out):
                out.append(cj)
            if len(out) == n:
                break
        return out
    s = pick(30, 35, 0.03, 1.0)
    if len(s) < n:
        s2 = pick(60, 50, 0.015, 1.5); s = s + [c for c in s2 if c not in s][: n - len(s)]
    return s


def ffs(i):
    f = np.load(FFS / f"{i:05d}.npz"); Z = f["Z"].astype(np.float64)
    return Z, (f["F"] == 1) & np.isfinite(Z) & (Z > 0.05)


def mogef(i):
    f = np.load(MOGEF / f"{i:05d}.npz"); Z = f["Z"].astype(np.float64)
    return Z, (f["F"] > 0) & np.isfinite(Z) & (Z > 0.05)


def sparse(i, H, W):
    p = SPARSE / f"{i:05d}.npz"
    if not p.exists():
        return np.full((H, W), np.nan)
    Z = np.load(p)["Z"].astype(np.float64); Z[~(Z > 0)] = np.nan; return Z


def backproject(ys, xs, z, Tc, K):
    Pc = np.stack([(xs - K[0, 2]) / K[0, 0] * z, (ys - K[1, 2]) / K[1, 1] * z, z], 1)
    return Pc @ Tc[:3, :3].T + Tc[:3, 3]


def jdump(obj, path):
    Path(path).write_text(json.dumps(obj, indent=1, default=lambda x: x.tolist() if hasattr(x, "tolist") else str(x)))

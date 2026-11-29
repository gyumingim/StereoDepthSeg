"""appear_20261129 shared paths / helpers (121801 frozen comparison set; reads only old runs, writes only runs/appear_20261129)."""
import json, struct, sys, time
from pathlib import Path

import cv2
import numpy as np

HOME = Path.home()
SCAN3D = HOME / "scanner/StereoDepthSeg-gsmap/scan3d"
V2 = SCAN3D / "runs/gsmap_20261125_121801_v2"
DUMP = V2 / "ba_partners2/run/dump_ba"            # 494 keyframes 960x540 undistorted + ba2 poses (cams.npz)
POSES_ALL = V2 / "ba_partners2/poses_all.npz"     # ba2 poses of all BA frames (partner frames)
POSE_SETS = dict(bap=V2 / "ba_partners/poses_all.npz", ba2=V2 / "ba_partners2/poses_all.npz", ba3=V2 / "w1/ba3/poses_all.npz")
REC_IMG = next((V2 / "w1/ba3/cache/rec").iterdir())   # undistorted 960x540 jpg of every BA frame (= gsm_rjudge photo source)
BASE_GLB = V2 / "w9/f2/tex_121801_ffsonly2_w9.glb"     # baseline map seed 0 (2DGS ffsonly_ba2/b/gs, e3c, w9 f2 texture)
BASE_GS = V2 / "ffsonly_ba2/b/gs/gaussians.pt"
NF = SCAN3D / "runs/noise_floor_20261128"
S1_GLB = NF / "seed1/tex_121801_ffsonly2_s1_w9.glb"; S1_GS = NF / "seed1/gs/gaussians.pt"
COMPO = SCAN3D / "runs/compo_20261129"
OUT = SCAN3D / "runs/appear_20261129"
sys.path.insert(0, str(SCAN3D / "gsmap")); sys.path.insert(0, str(SCAN3D / "gsplat"))


def now():
    return time.strftime("%F %T")


def wjson(p, d):
    Path(p).parent.mkdir(parents=True, exist_ok=True); Path(p).write_text(json.dumps(d, indent=1))


def cams():
    c = np.load(DUMP / "cams.npz")
    return c["kf"].astype(int), c["T"].astype(np.float64), c["Kr"].astype(np.float64), [int(v) for v in c["size"]], c


def vmask(c, W, H):
    mx, my = cv2.initUndistortRectifyMap(c["K"], c["dist"], None, c["Kr"], (W, H), cv2.CV_32FC1)
    return cv2.erode(((mx >= 0) & (mx <= W - 1) & (my >= 0) & (my <= H - 1)).astype(np.uint8), np.ones((7, 7), np.uint8)).astype(bool)


def load_glb(p):
    """(V float64, F int64, UV float32, tex BGR uint8) - single-primitive GLB as written by gsm_texture.write_glb."""
    b = open(p, "rb").read(); jl = struct.unpack("<I", b[12:16])[0]; j = json.loads(b[20:20 + jl]); bl = b[20 + jl + 8:]
    bv = j["bufferViews"]; g = lambda i: bl[bv[i]["byteOffset"]:bv[i]["byteOffset"] + bv[i]["byteLength"]]  # noqa: E731
    return (np.frombuffer(g(0), np.float32).reshape(-1, 3).astype(np.float64), np.frombuffer(g(2), np.uint32).reshape(-1, 3).astype(np.int64),
            np.frombuffer(g(1), np.float32).reshape(-1, 2), cv2.imdecode(np.frombuffer(g(3), np.uint8), 1))


def scene(V, F):
    import open3d as o3d
    sc = o3d.t.geometry.RaycastingScene(nthreads=8)
    sc.add_triangles(o3d.core.Tensor(V.astype(np.float32)), o3d.core.Tensor(F.astype(np.uint32))); return sc


def cast(sc, O, D):
    """rays origin O (n,3 or 3), unit dirs D (n,3) -> t_hit, primitive_ids, primitive_uvs."""
    import open3d as o3d
    O = np.broadcast_to(O, D.shape)
    r = sc.cast_rays(o3d.core.Tensor(np.concatenate([O, D], 1).astype(np.float32)), nthreads=8)
    return r["t_hit"].numpy(), r["primitive_ids"].numpy(), r["primitive_uvs"].numpy()


def tex_lookup(tex, UV, F, pid, buv, bilinear=True):
    """texture colour (BGR float) at barycentric (o3d primitive_uvs = (b1, b2)) of faces pid."""
    b1, b2 = buv[:, 0], buv[:, 1]; b0 = 1 - b1 - b2
    uvp = b0[:, None] * UV[F[pid, 0]] + b1[:, None] * UV[F[pid, 1]] + b2[:, None] * UV[F[pid, 2]]
    Ah, Aw = tex.shape[:2]
    if not bilinear:
        return tex[np.clip((uvp[:, 1] * Ah).astype(int), 0, Ah - 1), np.clip((uvp[:, 0] * Aw).astype(int), 0, Aw - 1)].astype(np.float64)
    x = (uvp[:, 0] * Aw - 0.5).astype(np.float32); y = (uvp[:, 1] * Ah - 0.5).astype(np.float32)
    return remap(tex, x, y).astype(np.float64)


def remap(im, u, v, w=4096):
    n = len(u); m = int(np.ceil(max(n, 1) / w)) * w; U = np.zeros(m, np.float32); Vv = np.zeros(m, np.float32); U[:n] = u; Vv[:n] = v
    return cv2.remap(im, U.reshape(-1, w), Vv.reshape(-1, w), cv2.INTER_LINEAR, borderMode=cv2.BORDER_REPLICATE).reshape(-1, im.shape[2] if im.ndim == 3 else 1)[:n]


def luma(bgr):
    """BGR (..., 3) 0..255 -> luminance (Rec.601)."""
    return 0.114 * bgr[..., 0] + 0.587 * bgr[..., 1] + 0.299 * bgr[..., 2]


def partner_frames():
    """the gsm_rjudge photo frame list (identical rule): kf = every 4th keyframe from index 2, partner = non-keyframe BA frames present
    in all three pose solutions, every 6th. Returns list of (frame, kind) and the ba2 pose dict."""
    kf, _, _, _, _ = cams(); n = len(kf)
    PA = {p: np.load(q) for p, q in POSE_SETS.items()}
    TF = {p: {int(f): PA[p]["T"][k] for k, f in enumerate(PA[p]["frames"]) if PA[p]["src"][k] == "ba"} for p in PA}
    kfs = set(int(x) for x in kf)
    common = sorted(set.intersection(*[set(TF[p]) for p in TF]) - kfs)
    fr = [(int(kf[ci]), "kf") for ci in range(2, n, 4) if all(int(kf[ci]) in TF[p] for p in TF)] + [(f, "partner") for f in common[::6]]
    return fr, TF["ba2"]

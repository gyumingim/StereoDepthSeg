"""Export the trained 2DGS (121801 ffsonly_ba2/b) for the Spark web viewer (site/walk2.html) + the 12 fixed compare viewpoints.

CPU only (torch on cpu, numpy). Inputs are read, never written.
Outputs:
  <site>/walk2/gs2d_sh3.spz        all Gaussians, SH degree 3, 2DGS surfels: 3rd scale written as exactly 0 (spz u8 0) so that
                                   Spark (enable2DGS) draws them as oriented 2D discs; with enable2DGS off they are flat 3DGS
  <site>/walk2/gs2d_lite_sh1.spz   400k subset (same rule as walk/gs_400k.splat: top-n by alpha x two largest scales), SH degree 1
  <site>/walk2/test_1k.ply / .spz  tiny files for the loader check (same 1000 Gaussians in both formats)
  <site>/view_compare/views.json   12 viewpoints: 6 on-path (capture points of walk_data.json, exact BA keyframe pose) and
                                   6 off-path (same point moved 30 cm sideways along the horizontal camera right + 20 deg yaw;
                                   yaw turns back toward the original target; sign alternates, flipped if the moved point is an obstacle cell)
  <site>/view_compare/photo_vXX.png  training photo of the on-path views (dump_ba/img, exact training target)

SPZ v2 layout (nianticlabs/spz, gzip of: 16 B header, then positions 24-bit fixed point, alpha u8, colour u8 (f_dc*0.15*255+127.5),
scales u8 ((ln s + 10) * 16), rotation xyz u8 (w >= 0), SH u8 (x*128+128, bucket 8 for degree 1, 16 for higher)).

Run (WSL, gsmap venv):  python gsm_walk2_export.py            (no arguments = the 121801 export above, unchanged)
  11-30 (newrec, review 5): every path is an argument:
  python gsm_walk2_export.py --gs GS/gaussians.pt --dump RUN/dump_ba --site SITE --name NAME [--walk-data walk_data.json] [--recording LABEL]
    -> SITE/NAME/{gs2d_sh3.spz, gs2d_lite_sh1.spz, test_1k.*, export.json} and SITE/NAME/view_compare/{views.json, photo_vXX.png}
    without --walk-data (a new recording has no walk viewer data yet): the 6 on-path views are 6 keyframes evenly spread over the
    recording, 'up' = minus the mean camera y axis (OpenCV y = down; assumes the phone was held upright, NOT checked), no obstacle grid.
"""
import argparse, gzip, json, os, shutil, struct, sys, time
from pathlib import Path
import numpy as np
import torch

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))
V2 = Path.home() / "scanner/StereoDepthSeg-gsmap/scan3d/runs/gsmap_20261125_121801_v2"
GS = V2 / "ffsonly_ba2/b/gs/gaussians.pt"
DUMP = V2 / "ba_partners2/run/dump_ba"
SITE = Path("/mnt/c/Users/a3162/scan3d_handoff/site")
OUT, VC = SITE / "walk2", SITE / "view_compare"
WALK = SITE / "walk/walk_data.json"
RECNAME = "121801"
C0 = 0.28209479177387814


def parse_args():
    global GS, DUMP, SITE, OUT, VC, WALK, RECNAME
    ap = argparse.ArgumentParser()
    ap.add_argument("--gs"); ap.add_argument("--dump"); ap.add_argument("--site"); ap.add_argument("--name")
    ap.add_argument("--walk-data"); ap.add_argument("--recording"); ap.add_argument("--ply", action="store_true"); ap.add_argument("--diag", action="store_true")
    a = ap.parse_args()
    if any(getattr(a, k) for k in ("gs", "dump", "site", "name")):
        if not all(getattr(a, k) for k in ("gs", "dump", "site", "name")):
            ap.error("--gs --dump --site --name go together")
        GS, DUMP, SITE = Path(a.gs), Path(a.dump), Path(a.site)
        OUT = SITE / a.name; VC = OUT / "view_compare"
        WALK = Path(a.walk_data) if a.walk_data else None; RECNAME = a.recording or a.name
    return a


def rel(p):
    return os.path.relpath(p, SITE).replace(os.sep, "/")


def write_spz(path, mean, sh0, shN, op_logit, log_s, quat_wxyz, deg, frac_bits=12, version=3, sh_full8=True):
    """version 3: rotation smallest-three (2-bit index + 3 x (sign + 9-bit magnitude)); sh_full8: plain 8-bit SH (no 5/4-bit buckets;
    the decoder just reads (u8 - 128) / 128, so this is still a valid spz, only the gzip ratio drops)."""
    n = len(mean)
    head = struct.pack("<IIIBBBB", 0x5053474E, version, n, deg, frac_bits, 0, 0)
    fx = np.round(mean.astype(np.float64) * (1 << frac_bits)).astype(np.int64)
    assert np.abs(fx).max() < (1 << 23), "position out of 24-bit range"
    fx = (fx & 0xFFFFFF).astype(np.uint32)
    pos = np.stack([fx & 0xFF, (fx >> 8) & 0xFF, (fx >> 16) & 0xFF], -1).astype(np.uint8).reshape(n, 9)
    alpha = np.clip(1 / (1 + np.exp(-op_logit)) * 255 + 0.5, 0, 255).astype(np.uint8)
    col = np.clip(sh0 * (0.15 * 255) + 127.5 + 0.5, 0, 255).astype(np.uint8)
    sc = np.clip((log_s + 10) * 16 + 0.5, 0, 255).astype(np.uint8)
    sc[:, 2] = 0                                                      # surfel: exact zero 3rd axis
    q = quat_wxyz / np.linalg.norm(quat_wxyz, axis=1, keepdims=True)
    if version == 2:
        q = q * np.where(q[:, :1] < 0, -1, 1)
        rot = np.clip(np.round(q[:, 1:] * 127.5 + 127.5), 0, 255).astype(np.uint8)
    else:
        xyzw = np.concatenate([q[:, 1:], q[:, :1]], 1)
        il = np.argmax(np.abs(xyzw), 1); xyzw = xyzw * np.where(xyzw[np.arange(n), il] < 0, -1, 1)[:, None]
        comp = np.zeros(n, np.uint64); cm = (1 << 9) - 1
        for i in range(4):
            m = il != i; v = xyzw[:, i]
            mag = np.clip(np.round(np.abs(v) / np.sqrt(0.5) * cm), 0, cm).astype(np.uint64); neg = (v < 0).astype(np.uint64)
            comp = np.where(m, (comp << np.uint64(10)) | (neg << np.uint64(9)) | mag, comp)
        comp = (comp | (il.astype(np.uint64) << np.uint64(30))).astype(np.uint32)
        rot = comp.view(np.uint8).reshape(n, 4)
    parts = [head, pos.tobytes(), alpha.tobytes(), col.tobytes(), sc.tobytes(), rot.tobytes()]
    if deg > 0:
        k = (deg + 1) ** 2 - 1
        s = shN[:, :k, :].astype(np.float64)
        qs = np.round(s * 128) + 128
        if not sh_full8:
            bucket = np.full((1, k, 1), 16.0); bucket[:, :3] = 8.0
            qs = np.floor((qs + bucket / 2) / bucket) * bucket
        parts.append(np.clip(qs, 0, 255).astype(np.uint8).reshape(n, k * 3).tobytes())
    raw = b"".join(parts)
    path.write_bytes(gzip.compress(raw, compresslevel=6))
    return len(raw), path.stat().st_size


def write_ply(path, mean, sh0, shN, op_logit, log_s, quat_wxyz):
    n = len(mean); k = shN.shape[1]
    names = ["x", "y", "z", "f_dc_0", "f_dc_1", "f_dc_2"] + [f"f_rest_{i}" for i in range(3 * k)] + ["opacity"] + \
            [f"scale_{i}" for i in range(3)] + [f"rot_{i}" for i in range(4)]
    ls = log_s.copy(); ls[:, 2] = -40.0                               # < e^-30 -> Spark reads as exact 0
    rest = shN.transpose(0, 2, 1).reshape(n, 3 * k)                   # PLY f_rest is channel-major
    arr = np.concatenate([mean, sh0, rest, op_logit[:, None], ls, quat_wxyz], 1).astype("<f4")
    hdr = "ply\nformat binary_little_endian 1.0\nelement vertex %d\n" % n + "".join(f"property float {m}\n" for m in names) + "end_header\n"
    path.write_bytes(hdr.encode() + arr.tobytes())


def main():
    a = parse_args()
    t0 = time.time(); OUT.mkdir(parents=True, exist_ok=True); VC.mkdir(parents=True, exist_ok=True)
    ck = torch.load(GS, map_location="cpu", weights_only=False)
    p = {k: v.float().numpy() for k, v in ck["params"].items()}
    mean, sh0, shN = p["means"], p["sh0"][:, 0, :], p["shN"]
    op, ls, qt = p["opacities"].reshape(-1), p["scales"], p["quats"]
    n = len(mean); print("gaussians", n, "sh_degree", ck["sh_degree"], "shN", shN.shape, flush=True)
    al = 1 / (1 + np.exp(-op)); keep = al * 255 + 0.5 >= 1            # same alpha drop as the old .splat (u8 alpha 0)
    idx = np.nonzero(keep)[0]
    info = {}
    info["full"] = dict(file=rel(OUT / "gs2d_sh3.spz"), n=int(len(idx)), sh=3)
    info["full"]["raw_bytes"], info["full"]["bytes"] = write_spz(OUT / "gs2d_sh3.spz", mean[idx], sh0[idx], shN[idx], op[idx], ls[idx], qt[idx], 3)
    es = np.exp(ls); s2 = np.sort(es, 1)[:, 1:]; score = al * s2[:, 0] * s2[:, 1]
    lite = idx[np.argsort(-score[idx])[:400000]]
    info["lite"] = dict(file=rel(OUT / "gs2d_lite_sh1.spz"), n=int(len(lite)), sh=1, rule="top-n by alpha x (two largest scales product)")
    info["lite"]["raw_bytes"], info["lite"]["bytes"] = write_spz(OUT / "gs2d_lite_sh1.spz", mean[lite], sh0[lite], shN[lite], op[lite], ls[lite], qt[lite], 1)
    rng = np.random.default_rng(0); t = rng.choice(idx, min(1000, len(idx)), replace=False)
    write_ply(OUT / "test_1k.ply", mean[t], sh0[t], shN[t], op[t], ls[t], qt[t])
    write_spz(OUT / "test_1k.spz", mean[t], sh0[t], shN[t], op[t], ls[t], qt[t], 3)
    np.save(OUT / "test_1k_ref.npy", np.concatenate([mean[t], np.exp(ls[t]), al[t, None]], 1))
    print("spz", info, round(time.time() - t0, 1), "s", flush=True)
    if "--ply" in sys.argv:                      # diagnostic only: float PLY of everything (456 MB) to separate spz quantization from the renderer
        write_ply(OUT / "_diag_full_sh3.ply", mean[idx], sh0[idx], shN[idx], op[idx], ls[idx], qt[idx]); print("ply written", flush=True)
    if "--diag" in sys.argv:                     # spz quantization ablation: v2 rotation + 8-bit SH ; v3 rotation + bucketed SH
        write_spz(OUT / "_diag_v2_sh8.spz", mean[idx], sh0[idx], shN[idx], op[idx], ls[idx], qt[idx], 3, version=2, sh_full8=True)
        write_spz(OUT / "_diag_v3_shb.spz", mean[idx], sh0[idx], shN[idx], op[idx], ls[idx], qt[idx], 3, version=3, sh_full8=False); print("diag written", flush=True)

    # ---- 12 viewpoints
    cams = np.load(DUMP / "cams.npz"); kf = [int(x) for x in cams["kf"]]; T = cams["T"]; Kr = cams["Kr"].astype(float)
    W, H = [int(v) for v in cams["size"]]
    assert np.abs(ck["T"] - T).max() == 0
    if WALK is not None:
        D = json.load(open(WALK)); caps = D["captures"]; G = D["grid"]
        import base64
        code = np.frombuffer(base64.b64decode(G["code_b64"]), np.uint8)
        def code_at(x, z):
            ix, iz = int((x - G["x0"]) // G["cell"]), int((z - G["z0"]) // G["cell"])
            return 0 if ix < 0 or iz < 0 or ix >= G["nx"] or iz >= G["nz"] else int(code[iz * G["nx"] + ix])
        up = -np.asarray(D["floor_plane"]["n"], float); up /= np.linalg.norm(up)   # world y is down; floor normal n points +y (down)
        up_rule = "minus the walk_data floor normal"
    else:                       # new recording: no walk viewer data -> keyframes as capture points, up from the cameras (assumption)
        caps = [dict(kf=f) for f in kf]
        def code_at(x, z):
            return 0
        up = -T[:, :3, 1].astype(float).mean(0); up /= np.linalg.norm(up)
        up_rule = "minus the mean camera y axis (phone held upright assumed, not checked)"
    ci = [int(round(v)) for v in np.linspace(0.06, 0.94, 6) * (len(caps) - 1)]
    def rot_axis(a, th):
        a = a / np.linalg.norm(a); K = np.array([[0, -a[2], a[1]], [a[2], 0, -a[0]], [-a[1], a[0], 0]])
        return np.eye(3) + np.sin(th) * K + (1 - np.cos(th)) * K @ K
    views = []
    for j, c in enumerate(ci):
        f = caps[c]["kf"]; Tc = T[kf.index(f)].astype(float)
        views.append(dict(id=f"v{j + 1:02d}", kind="on", cap=c, kf=f, T=Tc.round(6).tolist(), photo=rel(VC / f"photo_v{j + 1:02d}.png")))
        shutil.copyfile(DUMP / "img" / f"{f:05d}.png", VC / f"photo_v{j + 1:02d}.png")
    for j, c in enumerate(ci):
        f = caps[c]["kf"]; Tc = T[kf.index(f)].astype(float)
        right = Tc[:3, 0] - up * (Tc[:3, 0] @ up); right /= np.linalg.norm(right)
        sgn = 1 if j % 2 == 0 else -1
        for _ in range(2):
            pos = Tc[:3, 3] + sgn * 0.30 * right
            if code_at(pos[0], pos[2]) != 2: break
            sgn = -sgn
        R = rot_axis(up, np.radians(20) * sgn) @ Tc[:3, :3]    # +angle about 'up' (world -y) turns the view left: step right -> turn left (look back at the original target)
        To = np.eye(4); To[:3, :3] = R; To[:3, 3] = pos
        views.append(dict(id=f"v{j + 7:02d}", kind="off", cap=c, kf=f, side=("right" if sgn > 0 else "left"), shift_m=0.30, yaw_deg=20 * sgn,
                          grid_code=code_at(pos[0], pos[2]), T=To.round(6).tolist(), photo=None))
    vj = dict(made=time.strftime("%F %T"), recording=RECNAME, gaussians=str(GS), cams=str(DUMP / "cams.npz"), W=W, H=H, K=Kr.round(6).tolist(),
              pose="T = camera-to-world, OpenCV camera (x right, y down, z forward), ba2 world (y down)" if WALK is not None else
                   "T = camera-to-world, OpenCV camera (x right, y down, z forward), VIO world (axes not checked; up = " + up_rule + ")",
              up=up.round(6).tolist(), up_rule=up_rule,
              rule="on: capture points at 6%,23.6%,...,94% of walk_data.json captures (exact keyframe pose); off: same point +-30 cm along "
                   "horizontal camera right, yaw 20 deg about the floor normal back toward the original target (step right -> turn left); side alternates (R,L,R,...), flipped if obstacle",
              splats=info, views=views)
    json.dump(vj, open(VC / "views.json", "w"), indent=1)
    print("views", [(v["id"], v["kind"], v["kf"], v.get("side")) for v in views], round(time.time() - t0, 1), "s", flush=True)
    if a.name:                 # newrec completion marker (written last)
        tmp = OUT / "export.json.part"
        tmp.write_text(json.dumps(dict(made=time.strftime("%F %T"), recording=RECNAME, gaussians=str(GS), dump=str(DUMP), site=str(SITE), name=a.name,
                                       walk_data=str(WALK) if WALK else None, splats=info, views=rel(VC / "views.json"), runtime_s=round(time.time() - t0, 1)), indent=1))
        os.replace(tmp, OUT / "export.json")


if __name__ == "__main__":
    main()

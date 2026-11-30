#!/usr/bin/env python3
"""realism_20261129 RULER v2 (adopted 2026-11-30 before any gate verdict; see RULER_v2.md). Subcommands:

  build                 one-time ruler artefacts -> runs/realism_20261129/ruler_v2/ (frozen by sha256 afterwards)
                        ffs_mesh.ply   TSDF (tsdf_map, 1.5 cm voxel, z <= 4 m, min_obs 2) of FFS-only depth (ffsonly_ba2/fused F == 1)
                                       of all 494 keyframes, ba2 poses: the splat-independent shape reference for G3.
                        side_poses.npz 300 side poses (seed 20261130): anchors = 300 keyframes evenly along the path; centre moved
                                       15-40 cm along the horizontal camera right (random side), yaw 10-25 deg about the floor normal
                                       turned back toward the original 2 m target; side flipped / anchor skipped if the move crosses the
                                       mesh or ends < 20 cm from it. open = 200 (G3/G4), lock = 100 (lock box, morning only).
                        mesh_depth.npz FFS-mesh depth (open3d raycast) at every side pose, 960x540.
                        chunks.json    G2: 9 one-second chunks (60 frame indices), >= 120 frames apart: 3 most-rotation, 3 most-
                                       translation, 3 random; open 6 (2+2+2), lock 3; test = 5 BA frames (ba2) closest to each chunk
                                       centre; twin training holds out every keyframe inside any chunk (+-30 frames).
                        lock_g1.json   lock-box G1 frames = partner common[3::6] (r_heldout uses common[::6]).
  score OUT name=pt..   G3 + G4 + R5 + R6 for each map (open poses), per-map json OUT/<name>.json
  lock OUT name=pt..    the same G3/G4 on the 100 lock poses + G1 on lock_g1 frames (morning only)
  g2 OUT name=pt..      G2 on the chunk test frames (maps must be twin-trained with --hold-frames chunks)

G3 (per pose, pixels inside the valid image area that hit the FFS mesh): hole = alpha < 0.5; floater = alpha >= 0.5 and rendered
  expected depth < mesh depth - max(5 cm, 5 %); needle = share of ALL valid pixels whose alpha-weighted "needle" indicator > 0.5
  (needle Gaussian = opacity > 0.3 and largest / second-largest scale > 5; 2DGS: the two surfel axes). g3 = hole + floater + needle.
G4 (record only until its controls pass): KID (poly kernel (x.y/d+1)^3, unbiased, 50 subsets of 1000) between DINOv2 ViT-B/14 patch
  tokens (448x252, 32 random patches per image, seed fixed) of the renders at the open side poses (outside valid area = black, like
  the photos) and of 400 fixed real undistorted photos (every 4th BA frame).
R5 (record only): 600-frame side-swaying walk (anchors interpolated, +-20 cm sine sideways, period 100 frames): mean |rgb_t - warp(rgb_t-1)|
  on pixels with alpha > 0.5 in both and depth-consistent (< 3 %), and mean |delta mean luminance| between frames.
R6 (record only): n Gaussians, splat ply size, grad_ratio (mean Sobel magnitude render / photo) on the 161 G1 frames.
"""
import hashlib, json, os, sys, time
# 11-30: xformers 0.0.x has no fp32 / sm_120 kernel -> DINOv2 falls back to its plain torch attention (same maths, fp32).
os.environ.setdefault("XFORMERS_DISABLED", "1")
from pathlib import Path

import cv2
import numpy as np

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE.parent / "appear")); sys.path.insert(0, str(HERE.parent / "gsmap")); sys.path.insert(0, str(HERE.parent))
from common import POSES_ALL, REC_IMG, V2, cams, partner_frames, vmask  # noqa: E402

RV = HERE.parent / "runs/realism_20261129/ruler_v2"
FUSED = V2 / "ffsonly_ba2/fused"
SEED = 20261130


def now():
    return time.strftime("%F %T")


def sha(p):
    return hashlib.sha256(Path(p).read_bytes()).hexdigest()


# ------------------------------------------------------------------ build
def build():
    import open3d as o3d
    import tsdf_map
    RV.mkdir(parents=True, exist_ok=True)
    kf, T, K, (W, H), c0 = cams()
    tm = tsdf_map.TSDFMap(voxel_m=0.015, z_max=4.0, sigma_max=0.2, sigma_ok=0.04, min_obs=2, trunc_max=0.06, max_blocks=400000)
    img = np.zeros((H, W, 3), np.uint8)
    for c, i in enumerate(kf):
        d = np.load(FUSED / f"{i:05d}.npz"); Z = d["Z"]; V = (d["F"] == 1) & np.isfinite(Z) & (Z <= 4.0)
        if V.any():
            tm.integrate(np.where(V, Z, np.nan).astype(np.float32), V, img, float(K[0, 0]), float(K[0, 2]), float(K[1, 2]), 0.08, T[c],
                         sigma=np.where(V, 0.02, np.inf).astype(np.float32))
    tm.update_mesh(force=True); Vm, _, Fm = tm.mesh_arrays(); Vm = np.asarray(Vm, np.float64); Fm = np.asarray(Fm, np.int64)
    m = o3d.geometry.TriangleMesh(o3d.utility.Vector3dVector(Vm), o3d.utility.Vector3iVector(Fm))
    o3d.io.write_triangle_mesh(str(RV / "ffs_mesh.ply"), m)
    sc = o3d.t.geometry.RaycastingScene(nthreads=8); sc.add_triangles(o3d.core.Tensor(Vm.astype(np.float32)), o3d.core.Tensor(Fm.astype(np.uint32)))
    rng = np.random.default_rng(SEED)
    order = np.argsort(kf); anchors = order[np.linspace(0, len(kf) - 1, 300).round().astype(int)]
    poses, meta = [], []
    up = np.array([0.0, -1.0, 0.0])   # ba2 world: y down

    def cast1(o, dvec):
        r = sc.cast_rays(o3d.core.Tensor(np.r_[o, dvec][None].astype(np.float32)))
        return float(r["t_hit"].numpy()[0])

    def mindist(p):
        return float(sc.compute_distance(o3d.core.Tensor(p[None].astype(np.float32))).numpy()[0])   # open3d 0.20: unsigned distance (compute_squared_distance absent)

    def yaw(R, a):
        c, s = np.cos(a), np.sin(a); Ry = np.array([[c, 0, s], [0, 1, 0], [-s, 0, c]]); return Ry @ R
    for ai, c in enumerate(anchors):
        Tc = T[c]; R0 = Tc[:3, :3]; o = Tc[:3, 3]
        r = R0[:, 0].copy(); r[1] = 0; r /= np.linalg.norm(r)
        d = rng.uniform(0.15, 0.40); side = rng.choice([-1, 1]); ang = np.deg2rad(rng.uniform(10, 25)); ok = False
        for sgn in (side, -side):
            p = o + sgn * d * r
            if cast1(o, sgn * r) < d + 0.2 or mindist(p) < 0.2:
                continue
            tgt = o + R0[:, 2] * 2.0
            best = None
            for s2 in (1, -1):
                Rn = yaw(R0, s2 * ang); f = Rn[:, 2]; v = tgt - p; v /= np.linalg.norm(v)
                cosv = float(f @ v)
                if best is None or cosv > best[0]:
                    best = (cosv, Rn)
            Tn = np.eye(4); Tn[:3, :3] = best[1]; Tn[:3, 3] = p; poses.append(Tn)
            meta.append(dict(anchor_c=int(c), anchor_kf=int(kf[c]), d=float(d), side=int(sgn), yaw_deg=float(np.rad2deg(ang)))); ok = True; break
        if not ok:
            meta.append(dict(anchor_c=int(c), anchor_kf=int(kf[c]), skipped=True))
    P = np.stack(poses); idx = rng.permutation(len(P)); n_open = min(200, int(round(len(P) * 2 / 3)))
    open_ = np.sort(idx[:n_open]); lock = np.sort(idx[n_open:])
    np.savez(RV / "side_poses.npz", T=P, open=open_, lock=lock, K=K, size=np.array([W, H]))
    # mesh depth at every side pose
    vv, uu = np.mgrid[0:H, 0:W]; dirs_c = np.stack([(uu - K[0, 2]) / K[0, 0], (vv - K[1, 2]) / K[1, 1], np.ones_like(uu, float)], -1).reshape(-1, 3)
    Dm = np.zeros((len(P), H, W), np.float16)
    for i, Tn in enumerate(P):
        dw = dirs_c @ Tn[:3, :3].T; nrm = np.linalg.norm(dw, axis=1)
        rays = np.concatenate([np.broadcast_to(Tn[:3, 3], dw.shape), dw / nrm[:, None]], 1).astype(np.float32)
        t = sc.cast_rays(o3d.core.Tensor(rays))["t_hit"].numpy()
        z = (t / nrm).reshape(H, W); z[~np.isfinite(z)] = 0; z[z > 20] = 0; Dm[i] = z.astype(np.float16)
    np.savez_compressed(RV / "mesh_depth.npz", Z=Dm)
    # G2 chunks
    PA = np.load(POSES_ALL); frs = np.array([int(f) for f, s in zip(PA["frames"], PA["src"]) if s == "ba"]); TF = {int(f): PA["T"][k] for k, f in enumerate(PA["frames"]) if PA["src"][k] == "ba"}
    frs = np.sort(frs); lo, hi = frs.min() + 0.05 * (frs.max() - frs.min()), frs.max() - 0.05 * (frs.max() - frs.min())
    cands = []
    for cc in range(int(lo), int(hi), 10):
        inside = frs[(frs >= cc - 30) & (frs <= cc + 30)]
        if len(inside) < 8:
            continue
        a_, b_ = TF[int(inside[0])], TF[int(inside[-1])]
        tr = float(np.linalg.norm(a_[:3, 3] - b_[:3, 3])); Rr = a_[:3, :3].T @ b_[:3, :3]
        rot = float(np.degrees(np.arccos(np.clip((np.trace(Rr) - 1) / 2, -1, 1)))); cands.append((cc, tr, rot))
    chosen = []

    def far(cc):
        return all(abs(cc - x[0]) >= 120 for x in chosen)
    for key, kind in ((2, "rotation"), (1, "translation")):
        for cc in sorted(cands, key=lambda x: -x[key]):
            if far(cc[0]) and sum(1 for x in chosen if x[3] == kind) < 3:
                chosen.append((cc[0], cc[1], cc[2], kind))
    rest = [c for c in cands if far(c[0])]
    for j in rng.permutation(len(rest)):
        if sum(1 for x in chosen if x[3] == "random") >= 3:
            break
        if far(rest[j][0]):
            chosen.append((rest[j][0], rest[j][1], rest[j][2], "random"))
    chunks = []
    for kind in ("rotation", "translation", "random"):
        cs = [x for x in chosen if x[3] == kind]
        for j, x in enumerate(cs):
            cc = x[0]; near = sorted(frs[(frs >= cc - 30) & (frs <= cc + 30)], key=lambda f: abs(f - cc))[:5]
            near = [int(f) for f in near if (REC_IMG / f"{int(f):05d}.jpg").exists()]
            chunks.append(dict(centre=int(cc), lo=int(cc - 30), hi=int(cc + 30), kind=kind, translation_m=x[1], rotation_deg=x[2],
                               test_frames=near, box="lock" if j == 2 else "open"))
    held_kf = sorted(int(k) for k in kf if any(ch["lo"] <= k <= ch["hi"] for ch in chunks))
    train_c = [c for c in range(len(kf)) if int(kf[c]) not in set(held_kf)]
    dmin = []
    for ch in chunks:
        for f in ch["test_frames"]:
            dmin.append(float(np.min(np.linalg.norm(T[train_c, :3, 3] - TF[f][:3, 3], axis=1))))
    (RV / "chunks.json").write_text(json.dumps(dict(made=now(), chunks=chunks, held_kf=held_kf, n_held_kf=len(held_kf),
                                                     test_min_dist_to_train_m=dict(median=float(np.median(dmin)), min=float(np.min(dmin))), seed=SEED), indent=1))
    (RV / "hold_frames.txt").write_text("\n".join(str(k) for k in held_kf) + "\n")
    fr, _ = partner_frames(); kfs = set(int(x) for x in kf)
    PAc = {int(f) for f, s in zip(PA["frames"], PA["src"]) if s == "ba"}
    common = sorted(PAc - kfs)   # same rule as partner_frames but ba2 only (the 3-pose-set intersection is in partner_frames)
    g1 = [f for f, k in fr if k == "partner"]
    allc = sorted(set(common))
    lock_g1 = [f for f in allc[3::6] if f not in set(g1) and (REC_IMG / f"{f:05d}.jpg").exists()]
    (RV / "lock_g1.json").write_text(json.dumps(dict(made=now(), rule="ba2 BA non-keyframes [3::6], not in G1, photo exists", frames=lock_g1)))
    side_d = [m_["d"] for m_ in meta if not m_.get("skipped")]
    info = dict(made=now(), script=__file__, rules=__doc__, n_mesh_v=len(Vm), n_mesh_f=len(Fm), n_side=len(P), n_open=len(open_), n_lock=len(lock),
                n_skipped=sum(1 for m_ in meta if m_.get("skipped")), side_d_m=[float(np.min(side_d)), float(np.max(side_d))],
                mesh_hit_share=float((Dm > 0).mean()), n_chunks=len(chunks), n_lock_g1=len(lock_g1), pose_meta=meta)
    (RV / "build.json").write_text(json.dumps(info, indent=1))
    sums = {p.name: sha(p) for p in sorted(RV.iterdir()) if p.suffix in (".ply", ".npz", ".json", ".txt") and p.name not in ("SHA256.json", "build.json")}
    (RV / "SHA256.json").write_text(json.dumps(sums, indent=1)); print(json.dumps({k: v for k, v in info.items() if k not in ("pose_meta", "rules")}))


# ------------------------------------------------------------------ render
class Map:
    def __init__(self, path, dev="cuda", lite=0):
        import torch
        import gsm_isp
        ck = torch.load(path, map_location="cpu", weights_only=False); a = ck.get("args", {})
        self.W, self.H = [int(v) for v in ck["size"]]; self.surfel = bool(a.get("surfel", 0)); self.mode = "antialiased" if a.get("antialiased", 0) else "classic"
        pr = {k: v.to(dev) for k, v in ck["params"].items()}
        if lite:   # known-bad control: the walk/sparklite subset rule (top-n by alpha x two largest scales)
            al = torch.sigmoid(pr["opacities"]); s = torch.exp(pr["scales"]); s2 = s[:, :2].prod(1) if self.surfel else torch.sort(s, 1).values[:, 1:].prod(1)
            keep = torch.argsort(-(al * s2))[:lite]; pr = {k: v[keep] for k, v in pr.items()}
        self.isp = gsm_isp.load(ck["isp"]["kind"], ck["isp"]["state"], len(ck["kf"]), self.W, self.H, dev) if ck.get("isp") else None
        if os.environ.get("R_NO_ISP") == "1":   # 11-30: score what the viewer shows (export does not bake CRF / vignetting; RULER_v2 rule)
            self.isp = None
        self.q = torch.nn.functional.normalize(pr["quats"], dim=-1); self.s = torch.exp(pr["scales"]); self.o = torch.sigmoid(pr["opacities"])
        self.sh = torch.cat([pr["sh0"], pr["shN"]], 1); self.deg = int(ck["sh_degree"]); self.m = pr["means"]; self.n = len(self.m)
        sv = self.s[:, :2] if self.surfel else self.s; ss = torch.sort(sv, 1, descending=True).values
        ind = ((self.o > 0.3) & (ss[:, 0] / ss[:, 1].clamp(min=1e-9) > 5)).float()
        self.needle_col = ind[:, None].repeat(1, 3).contiguous()
        self.info = dict(surfel=self.surfel, rasterize_mode=self.mode, isp=ck["isp"]["kind"] if ck.get("isp") else None, n_gauss=self.n,
                         needle_share=float(ind.mean()), lite=lite)

    def render(self, Tcw_inv, K, colors=None, ed=True):
        import torch
        with torch.no_grad():   # ruler renders only (11-30 fix: numpy() on grad tensors)
            return self._render(Tcw_inv, K, colors, ed)

    def _render(self, Tcw_inv, K, colors=None, ed=True):
        import torch
        from gsplat import rasterization, rasterization_2dgs
        vm = torch.from_numpy(Tcw_inv).float().cuda()[None]; Kt = torch.from_numpy(K).float().cuda()[None]
        col = self.sh if colors is None else colors; deg = self.deg if colors is None else None
        if colors is not None and self.surfel:   # gsplat 1.5.3 rasterization_2dgs: plain colours need the camera dim [C, N, D]
            col = colors[None]
        mode = ("RGB+ED" if ed else "RGB")
        if self.surfel:
            r = rasterization_2dgs(self.m, self.q, self.s, self.o, col, vm, Kt, self.W, self.H, sh_degree=deg, render_mode=mode, near_plane=0.02, far_plane=20.0)
        else:
            r = rasterization(self.m, self.q, self.s, self.o, col, vm, Kt, self.W, self.H, sh_degree=deg, render_mode=mode, near_plane=0.02,
                              far_plane=20.0, packed=False, rasterize_mode=self.mode)
        out = r[0][0]; al = r[1][0, ..., 0]; rgb = out[..., :3]
        if colors is None and self.isp is not None:
            rgb = self.isp.apply(rgb, None)
        return rgb.clamp(0, 1), (out[..., 3] if ed else None), al


def dino():
    import torch
    m = torch.hub.load(str(Path.home() / ".cache/torch/hub/facebookresearch_dinov2_main"), "dinov2_vitb14", source="local", pretrained=False)
    m.load_state_dict(torch.load(Path.home() / ".cache/torch/hub/checkpoints/dinov2_vitb14_pretrain.pth", map_location="cpu")); return m.cuda().eval()


def dino_feats(model, ims, rng, n_patch=32):
    """ims: list of HxWx3 float RGB 0..1 (numpy) -> (len*n_patch, 768)."""
    import torch
    mean = torch.tensor([0.485, 0.456, 0.406]).cuda()[:, None, None]; std = torch.tensor([0.229, 0.224, 0.225]).cuda()[:, None, None]
    F = []
    with torch.no_grad():
        for im in ims:
            x = torch.from_numpy(cv2.resize(im.astype(np.float32), (448, 252), interpolation=cv2.INTER_AREA)).cuda().permute(2, 0, 1)
            t = model.forward_features(((x - mean) / std)[None])["x_norm_patchtokens"][0]
            F.append(t[torch.from_numpy(rng.choice(len(t), n_patch, replace=False)).cuda()].cpu().numpy())
    return np.concatenate(F)


def kid(X, Y, n_sub=50, m=1000, seed=0):
    rng = np.random.default_rng(seed); d = X.shape[1]; vals = []
    for _ in range(n_sub):
        x = X[rng.choice(len(X), m, replace=False)].astype(np.float64); y = Y[rng.choice(len(Y), m, replace=False)].astype(np.float64)
        kxx = (x @ x.T / d + 1) ** 3; kyy = (y @ y.T / d + 1) ** 3; kxy = (x @ y.T / d + 1) ** 3
        vals.append((kxx.sum() - np.trace(kxx)) / (m * (m - 1)) + (kyy.sum() - np.trace(kyy)) / (m * (m - 1)) - 2 * kxy.mean())
    return float(np.mean(vals)), float(np.std(vals))


_PHOTO_F = {}


def photo_feats(model):
    if "f" not in _PHOTO_F:
        PA = np.load(POSES_ALL); frs = sorted(int(f) for f, s in zip(PA["frames"], PA["src"]) if s == "ba")[::4][:400]
        ims = [cv2.cvtColor(cv2.imread(str(REC_IMG / f"{f:05d}.jpg")), cv2.COLOR_BGR2RGB).astype(np.float32) / 255 for f in frs if (REC_IMG / f"{f:05d}.jpg").exists()]
        _PHOTO_F["f"] = dino_feats(model, ims, np.random.default_rng(SEED + 1)); _PHOTO_F["n"] = len(ims)
    return _PHOTO_F["f"]


def g3g4(mp, poses, Dm, vm, K, model, keep_ims=None):
    res = dict(hole=[], floater=[], needle=[], behind=[]); ims = []
    for i, Tn in enumerate(poses):
        Ti = np.linalg.inv(Tn); rgb, ed, al = mp.render(Ti, K)
        _, _, nd = None, None, None
        nrgb, _, _ = mp.render(Ti, K, colors=mp.needle_col, ed=False)
        al = al.cpu().numpy(); ed = ed.cpu().numpy(); nv = nrgb[..., 0].cpu().numpy(); D = Dm[i].astype(np.float32)
        hit = (D > 0) & vm; nh = max(int(hit.sum()), 1)
        tol = np.maximum(0.05, 0.05 * D)
        res["hole"].append(float(((al < 0.5) & hit).sum() / nh))
        res["floater"].append(float(((al >= 0.5) & hit & (ed < D - tol)).sum() / nh))
        res["behind"].append(float(((al >= 0.5) & hit & (ed > D + tol)).sum() / nh))
        res["needle"].append(float((nv[vm] > 0.5).mean()))
        im = rgb.cpu().numpy() * vm[..., None]; ims.append(im)
        if keep_ims is not None and i in keep_ims:
            keep_ims[i] = (im * 255).astype(np.uint8)
    out = {k: float(np.mean(v)) for k, v in res.items()}; out["g3"] = out["hole"] + out["floater"] + out["needle"]
    out["per_pose"] = res
    if model is not None:
        fr_ = dino_feats(model, ims, np.random.default_rng(SEED + 2)); k_, ks = kid(fr_, photo_feats(model)); out["g4_kid"] = k_; out["g4_kid_sd"] = ks
    return out


def r5(mp, K, vm):
    import torch
    kf, T, _, (W, H), _ = cams(); order = np.argsort(kf); P = T[order][::2]
    n = 600; tt = np.linspace(0, len(P) - 1, n); res, lumj = [], []
    prev = None; vv, uu = np.mgrid[0:H, 0:W]
    for j, t in enumerate(tt):
        a = int(np.floor(t)); b = min(a + 1, len(P) - 1); w = t - a
        Ta = P[a]; Tb = P[b]; c = (1 - w) * Ta[:3, 3] + w * Tb[:3, 3]
        from scipy.spatial.transform import Rotation as Rot, Slerp
        R_ = Slerp([0, 1], Rot.from_matrix(np.stack([Ta[:3, :3], Tb[:3, :3]])))([w]).as_matrix()[0]
        r = R_[:, 0].copy(); r[1] = 0; r /= max(np.linalg.norm(r), 1e-9); c = c + 0.2 * np.sin(2 * np.pi * j / 100) * r
        Tn = np.eye(4); Tn[:3, :3] = R_; Tn[:3, 3] = c
        rgb, ed, al = mp.render(np.linalg.inv(Tn), K); rgb = rgb.cpu().numpy(); ed = ed.cpu().numpy(); al = al.cpu().numpy()
        lum = float((rgb[vm] @ np.array([0.299, 0.587, 0.114])).mean())
        if prev is not None:
            prgb, ped, pal, pT, plum = prev
            ok = vm & (al > 0.5)
            z = ed[ok]; X = np.stack([(uu[ok] - K[0, 2]) / K[0, 0] * z, (vv[ok] - K[1, 2]) / K[1, 1] * z, z], 1)
            Xw = X @ Tn[:3, :3].T + Tn[:3, 3]; Pi = np.linalg.inv(pT); Xp = Xw @ Pi[:3, :3].T + Pi[:3, 3]
            zp = Xp[:, 2]; up = Xp[:, 0] / np.maximum(zp, 1e-6) * K[0, 0] + K[0, 2]; vp = Xp[:, 1] / np.maximum(zp, 1e-6) * K[1, 1] + K[1, 2]
            ui, vi = np.round(up).astype(int), np.round(vp).astype(int); g = (zp > 0.05) & (ui >= 0) & (ui < W) & (vi >= 0) & (vi < H)
            g[g] &= (pal[vi[g], ui[g]] > 0.5) & (np.abs(ped[vi[g], ui[g]] - zp[g]) < 0.03 * zp[g])
            if g.sum() > 1000:
                res.append(float(np.abs(rgb[ok][g] - prgb[vi[g], ui[g]]).mean())); lumj.append(abs(lum - plum))
        prev = (rgb, ed, al, Tn, lum)
    return dict(r5_warp_err=float(np.mean(res)), r5_lum_jump=float(np.mean(lumj)), r5_pairs=len(res))


def r6(mp, K):
    fr, TF = partner_frames(); fr = [f for f, k in fr if k == "partner"]; kf, _, _, (W, H), c0 = cams(); vm = vmask(c0, W, H)
    er = cv2.erode(vm.astype(np.uint8), np.ones((5, 5), np.uint8)).astype(bool); gr = []
    for f in fr:
        rgb, _, _ = mp.render(np.linalg.inv(TF[f]), K, ed=False); a = cv2.cvtColor((rgb.cpu().numpy()).astype(np.float32), cv2.COLOR_RGB2GRAY)
        g = cv2.cvtColor(cv2.imread(str(REC_IMG / f"{f:05d}.jpg")).astype(np.float32) / 255, cv2.COLOR_BGR2GRAY)
        ma = np.hypot(cv2.Sobel(a, cv2.CV_32F, 1, 0), cv2.Sobel(a, cv2.CV_32F, 0, 1)); mg = np.hypot(cv2.Sobel(g, cv2.CV_32F, 1, 0), cv2.Sobel(g, cv2.CV_32F, 0, 1))
        gr.append(float(ma[er].mean() / max(mg[er].mean(), 1e-9)))
    return dict(r6_grad_ratio=float(np.mean(gr)))


def check_frozen():
    s = json.loads((RV / "SHA256.json").read_text())
    for k, v in s.items():
        assert sha(RV / k) == v, f"ruler_v2 artefact changed: {k}"
    return s


def score(outdir, maps, lock=False):
    import torch
    frozen = check_frozen(); outdir = Path(outdir); outdir.mkdir(parents=True, exist_ok=True)
    sp = np.load(RV / "side_poses.npz"); Dm = np.load(RV / "mesh_depth.npz")["Z"]; K = sp["K"]
    kf, _, _, (W, H), c0 = cams(); vm = vmask(c0, W, H)
    sel = sp["lock"] if lock else sp["open"]; model = dino()
    for nm, p in maps.items():
        lite = 0
        if ":lite" in p:
            p, lite = p.split(":lite")[0], int(p.split(":lite")[1])
        t0 = time.time(); mp = Map(p, lite=lite)
        keep = {int(i): None for i in range(0, len(sel), 25)}
        o = dict(made=now(), map=p, name=nm, box="lock" if lock else "open", ruler_sha=frozen, gsplat=__import__("gsplat").__version__,
                 torch=torch.__version__, info=mp.info)
        o.update(g3g4(mp, sp["T"][sel], Dm[sel], vm, K, model, keep_ims=keep))
        if not lock:
            o.update(r5(mp, K, vm)); o.update(r6(mp, K))
            o["ply_mb"] = round(Path(p).with_name("splat.ply").stat().st_size / 2 ** 20, 1) if Path(p).with_name("splat.ply").exists() else None
        for i, im in keep.items():
            if im is not None:
                cv2.imwrite(str(outdir / f"{nm}_side{i:03d}.jpg"), cv2.cvtColor(im, cv2.COLOR_RGB2BGR), [cv2.IMWRITE_JPEG_QUALITY, 85])
        o["runtime_s"] = round(time.time() - t0, 1)
        (outdir / f"{nm}{'_lock' if lock else ''}.json").write_text(json.dumps(o, indent=1))
        print(nm, {k: v for k, v in o.items() if k in ("g3", "hole", "floater", "needle", "behind", "g4_kid", "r5_warp_err", "r5_lum_jump", "r6_grad_ratio")}, flush=True)
        del mp; torch.cuda.empty_cache()


def g2(outdir, maps, lock=False):
    """G2 on the held chunk frames. 11-30 ORCH v5 (Fable c14 check): only the OPEN chunks unless lock=True (cmd g2lock, morning only);
    adds psnr_al = PSNR after a per-frame per-channel affine colour fit render->photo on valid px (removes exposure / tint offsets,
    record + c14t gate); per-chunk means in chunks_mean."""
    import torch
    import lpips
    check_frozen(); ch = json.loads((RV / "chunks.json").read_text()); _, TF = partner_frames(); PA = np.load(POSES_ALL)
    TF = {int(f): PA["T"][k] for k, f in enumerate(PA["frames"]) if PA["src"][k] == "ba"}
    kf, _, K, (W, H), c0 = cams(); vm = vmask(c0, W, H); mt = torch.from_numpy(vm).float().cuda()[..., None]
    lp = lpips.LPIPS(net="alex", verbose=False).cuda(); outdir = Path(outdir); outdir.mkdir(parents=True, exist_ok=True)
    for nm, p in maps.items():
        mp = Map(p); res = {}
        for ci, c in enumerate(ch["chunks"]):
            if (c["box"] == "lock") != lock:
                continue
            for f in c["test_frames"]:
                rgb, _, _ = mp.render(np.linalg.inv(TF[f]), K, ed=False)
                g = torch.from_numpy(cv2.cvtColor(cv2.imread(str(REC_IMG / f"{f:05d}.jpg")), cv2.COLOR_BGR2RGB)).float().div(255).cuda()
                xm = rgb * mt + g * (1 - mt); x, y = xm.permute(2, 0, 1)[None], g.permute(2, 0, 1)[None]
                se = (((rgb - g) ** 2).mean(-1) * mt[..., 0]).sum() / mt.sum()
                vv = mt[..., 0] > 0.5; A = rgb[vv]; B = g[vv]; ral = torch.empty_like(A)
                for k in range(3):
                    X = torch.stack([A[:, k], torch.ones_like(A[:, k])], 1); sol = torch.linalg.lstsq(X, B[:, k:k + 1]).solution
                    ral[:, k] = (X @ sol)[:, 0]
                sal = ((ral - B) ** 2).mean()
                res.setdefault(c["box"], []).append(dict(frame=f, chunk=ci, kind=c["kind"], lpips=float(lp(x * 2 - 1, y * 2 - 1)),
                                                         psnr=float(-10 * torch.log10(se)), psnr_al=float(-10 * torch.log10(sal))))
        o = dict(made=now(), map=p, name=nm, info=mp.info)
        for b, v in res.items():
            cm = {str(ci): {m: float(np.mean([x[m] for x in v if x["chunk"] == ci])) for m in ("lpips", "psnr", "psnr_al")}
                  for ci in sorted({x["chunk"] for x in v})}
            o[b] = dict(lpips=float(np.mean([x["lpips"] for x in v])), psnr=float(np.mean([x["psnr"] for x in v])),
                        psnr_al=float(np.mean([x["psnr_al"] for x in v])), n=len(v), chunks_mean=cm, per=v)
        (outdir / f"{nm}_g2{'_lock' if lock else ''}.json").write_text(json.dumps(o, indent=1))
        print(nm, {b: {k: o[b][k] for k in ("lpips", "psnr", "psnr_al", "n")} for b in res}, flush=True)
        del mp; torch.cuda.empty_cache()


def lock_g1(outdir, maps):
    """lock-box G1: r_heldout rule on lock_g1 frames."""
    import torch
    import lpips
    fr = json.loads((RV / "lock_g1.json").read_text())["frames"]; PA = np.load(POSES_ALL)
    TF = {int(f): PA["T"][k] for k, f in enumerate(PA["frames"]) if PA["src"][k] == "ba"}
    kf, _, K, (W, H), c0 = cams(); vm = vmask(c0, W, H); mt = torch.from_numpy(vm).float().cuda()[..., None]
    lp = lpips.LPIPS(net="alex", verbose=False).cuda(); outdir = Path(outdir)
    for nm, p in maps.items():
        mp = Map(p); L, Ps = [], []
        for f in fr:
            rgb, _, _ = mp.render(np.linalg.inv(TF[f]), K, ed=False)
            g = torch.from_numpy(cv2.cvtColor(cv2.imread(str(REC_IMG / f"{f:05d}.jpg")), cv2.COLOR_BGR2RGB)).float().div(255).cuda()
            xm = rgb * mt + g * (1 - mt); L.append(float(lp(xm.permute(2, 0, 1)[None] * 2 - 1, g.permute(2, 0, 1)[None] * 2 - 1)))
            Ps.append(float(-10 * torch.log10((((rgb - g) ** 2).mean(-1) * mt[..., 0]).sum() / mt.sum())))
        o = json.loads((outdir / f"{nm}_lock.json").read_text()) if (outdir / f"{nm}_lock.json").exists() else {}
        o.update(g1_lock_lpips=float(np.mean(L)), g1_lock_psnr=float(np.mean(Ps)), g1_lock_n=len(fr))
        (outdir / f"{nm}_lock.json").write_text(json.dumps(o, indent=1)); print(nm, o["g1_lock_lpips"], o["g1_lock_psnr"], flush=True)
        del mp; torch.cuda.empty_cache()


if __name__ == "__main__":
    cmd = sys.argv[1]
    if cmd == "build":
        build()
    elif cmd in ("score", "lock", "g2", "g2lock"):
        maps = dict(s.split("=", 1) for s in sys.argv[3:])
        if cmd == "score":
            score(sys.argv[2], maps)
        elif cmd == "lock":
            score(sys.argv[2], maps, lock=True); lock_g1(sys.argv[2], maps)
        else:
            g2(sys.argv[2], maps, lock=(cmd == "g2lock"))

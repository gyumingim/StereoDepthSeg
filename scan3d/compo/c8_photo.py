#!/usr/bin/env python3
"""compo G3 (CPU): textured render vs real photo, rule copied from gsm_rjudge.cmd_photo (ray-cast 960x540, nearest texel,
area-downsample to 480x270, own ba2 poses, valid-undistort mask eroded 7 px), restricted to the desk window:
  kf      = the 24 desk keyframes (texture sources, NOT held out)
  partner = every non-keyframe BA frame (poses_all src == 'ba') with 2539 <= frame <= 2652 (held out, no subsampling)
Maps: baseline = tex_121801_baselineR.glb (w9 f2 faces in R), compo = tex_121801_compo.glb. Both are region-R crops.
Per frame: hit_share (hits / pixels whose ray meets box R), psnr_common (pixels hit by both), psnr_union (pixels hit by either,
misses = black), per-object psnr on seg2 masks (kf only, pixels hit by both). Paired diff compo - baseline: mean, se, z.
out: judge/photo.json, judge/photo_perframe.npz, judge/side_<kf>.jpg (photo | baseline | compo)"""
import json, sys

import cv2
import numpy as np
import open3d as o3d

from common import OUT, REC_IMG, POSES_ALL, cams, now, wjson, KF_LO, KF_HI
import glb


def vmask(c, W, H):
    mx, my = cv2.initUndistortRectifyMap(c["K"], c["dist"], None, c["Kr"], (W, H), cv2.CV_32FC1)
    return cv2.erode(((mx >= 0) & (mx <= W - 1) & (my >= 0) & (my <= H - 1)).astype(np.uint8), np.ones((7, 7), np.uint8)).astype(bool)


class Map:
    def __init__(self, path):
        ms = glb.read(path); self.ms = ms; V, F, off, self.fm = [], [], 0, []
        for i, m in enumerate(ms):
            V.append(m["V"]); F.append(m["F"] + off); off += len(m["V"]); self.fm.append(np.full(len(m["F"]), i))
        self.V, self.F, self.fm = np.concatenate(V), np.concatenate(F), np.concatenate(self.fm)
        self.UV = np.concatenate([m["UV"] for m in ms]); self.names = [m["name"] for m in ms]
        self.sc = o3d.t.geometry.RaycastingScene(nthreads=8)
        self.sc.add_triangles(o3d.core.Tensor(self.V.astype(np.float32)), o3d.core.Tensor(self.F.astype(np.uint32)))

    def render(self, T, ray, H, W):
        d = ray @ T[:3, :3].T
        r = self.sc.cast_rays(o3d.core.Tensor(np.concatenate([np.broadcast_to(T[:3, 3], d.shape), d], 1).astype(np.float32)), nthreads=8)
        pid = r["primitive_ids"].numpy(); hit = pid != 4294967295; bu = r["primitive_uvs"].numpy(); img = np.zeros((H * W, 3), np.uint8)
        q = pid[hit].astype(np.int64); b1, b2 = bu[hit, 0], bu[hit, 1]; b0 = 1 - b1 - b2; F = self.F
        uvp = b0[:, None] * self.UV[F[q, 0]] + b1[:, None] * self.UV[F[q, 1]] + b2[:, None] * self.UV[F[q, 2]]
        mi = self.fm[q]; out = np.zeros((len(q), 3), np.uint8)
        for i, m in enumerate(self.ms):
            s = mi == i
            if s.any():
                Ah, Aw = m["tex"].shape[:2]
                out[s] = m["tex"][np.clip((uvp[s, 1] * Ah).astype(int), 0, Ah - 1), np.clip((uvp[s, 0] * Aw).astype(int), 0, Aw - 1)]
        img[hit] = out; nm = np.full(H * W, -1); nm[hit] = mi
        return img.reshape(H, W, 3), hit.reshape(H, W), nm.reshape(H, W)


def psnr(a, b, m):
    return float(-10 * np.log10(((a - b) ** 2)[m].mean())) if m.sum() > 100 else np.nan


def main():
    seed = sys.argv[1] if len(sys.argv) > 1 else "0"
    compo_glb = OUT / ("tex_121801_compo.glb" if seed == "0" else f"tex_121801_compo_s{seed}.glb")
    (OUT / "judge").mkdir(exist_ok=True)
    kf, Tk, K, (W, H), c = cams(); w, h = W // 2, H // 2
    vm = cv2.resize(vmask(c, W, H).astype(np.uint8), (w, h), interpolation=cv2.INTER_NEAREST).astype(bool)
    reg = json.loads((OUT / "region.json").read_text()); lo, hi = np.array(reg["lo"]), np.array(reg["hi"])
    PA = np.load(POSES_ALL); TF = {int(f): PA["T"][i] for i, f in enumerate(PA["frames"]) if PA["src"][i] == "ba"}
    kfs = set(int(x) for x in kf)
    fr = [(k, "kf") for k in reg["kf"]] + [(f, "partner") for f in sorted(TF) if KF_LO <= f <= KF_HI and f not in kfs]
    fr = [(f, t) for f, t in fr if (REC_IMG / f"{f:05d}.jpg").exists() and f in TF]
    uf, vf = np.meshgrid(np.arange(W) + 0.5, np.arange(H) + 0.5)
    ray = np.stack([(uf - K[0, 2]) / K[0, 0], (vf - K[1, 2]) / K[1, 1], np.ones_like(uf)], -1).reshape(-1, 3)
    maps = dict(baseline=Map(OUT / "tex_121801_baselineR.glb"), compo=Map(compo_glb))
    names = json.loads((OUT / "seg2/seg.json").read_text())["names"]
    cols = ["hit_share_R", "psnr_common", "psnr_union_black", "common_share"]
    R = np.full((len(fr), 2, len(cols)), np.nan); OBJ = np.full((len(fr), 2, len(names)), np.nan)
    side_kf = [2558, 2580, 2599, 2620, 2647]
    for fi, (f, kind) in enumerate(fr):
        T = TF[f]; gt = cv2.resize(cv2.imread(str(REC_IMG / f"{f:05d}.jpg")), (w, h), interpolation=cv2.INTER_AREA).astype(np.float64) / 255
        # pixels whose ray meets box R (slab test)
        d = ray @ T[:3, :3].T; o = T[:3, 3]
        with np.errstate(divide="ignore", invalid="ignore"):
            t1 = (lo - o) / d; t2 = (hi - o) / d
        tmin = np.nanmax(np.minimum(t1, t2), 1); tmax = np.nanmin(np.maximum(t1, t2), 1)
        inR = cv2.resize(((tmax >= np.maximum(tmin, 0)).reshape(H, W)).astype(np.float32), (w, h), interpolation=cv2.INTER_AREA) > 0.99
        den = (inR & vm).sum(); ims, hits, nms = [], [], []
        for mn in ("baseline", "compo"):
            im, ht, nm = maps[mn].render(T, ray, H, W); ims.append(cv2.resize(im, (w, h), interpolation=cv2.INTER_AREA).astype(np.float64) / 255)
            hits.append((cv2.resize(ht.astype(np.float32), (w, h), interpolation=cv2.INTER_AREA) > 0.99) & vm); nms.append((im, ht, nm))
        com = hits[0] & hits[1]; uni = hits[0] | hits[1]
        if kind == "kf":
            L = cv2.resize(cv2.imread(str(OUT / "seg2/labels" / f"{f:05d}.png"), 0), (w, h), interpolation=cv2.INTER_NEAREST)
        for mi in range(2):
            a = ims[mi]; R[fi, mi, 0] = (hits[mi] & inR).sum() / max(den, 1); R[fi, mi, 1] = psnr(a, gt, com)
            R[fi, mi, 2] = psnr(np.where(hits[mi][..., None], a, 0), gt, uni); R[fi, mi, 3] = com.sum() / vm.sum()
            if kind == "kf":
                for oi in range(len(names)):
                    OBJ[fi, mi, oi] = psnr(a, gt, com & (L == oi + 1))
        if kind == "kf" and f in side_kf:
            ph = cv2.imread(str(REC_IMG / f"{f:05d}.jpg")); tiles = [ph] + [x[0] for x in nms]
            for t, lab in zip(tiles, ["photo", "current mesh (w9)", "compo"]):
                cv2.putText(t, lab, (10, 30), 0, 0.9, (0, 255, 255), 2)
            cv2.imwrite(str(OUT / "judge" / f"side_{f}{'' if seed == '0' else '_s' + seed}.jpg"), np.hstack(tiles), [cv2.IMWRITE_JPEG_QUALITY, 88])
        if fi % 10 == 0:
            print(fi, len(fr), f, kind, np.round(R[fi], 3).tolist(), flush=True)
    kind = np.array([k for _, k in fr]); frames = np.array([f for f, _ in fr])
    np.savez_compressed(OUT / "judge" / f"photo_perframe_s{seed}.npz", R=R, OBJ=OBJ, cols=cols, frames=frames, kind=kind, names=names)
    res = dict(made=now(), rules=__doc__, inputs=dict(baseline=str(OUT / "tex_121801_baselineR.glb"), compo=str(compo_glb), images=str(REC_IMG), poses=str(POSES_ALL)),
               n_frames={k: int((kind == k).sum()) for k in ("kf", "partner")}, table={}, diff={}, per_object_kf={})
    for k in ("kf", "partner"):
        s = kind == k; res["table"][k] = {mn: {c_: round(float(np.nanmean(R[s, mi, ci])), 4) for ci, c_ in enumerate(cols)} for mi, mn in enumerate(("baseline", "compo"))}
        res["diff"][k] = {}
        for ci, c_ in enumerate(cols[:3]):
            x = R[s, 1, ci] - R[s, 0, ci]; x = x[np.isfinite(x)]; se = float(x.std(ddof=1) / np.sqrt(len(x))) if len(x) > 1 else np.nan
            res["diff"][k][c_] = dict(diff=round(float(x.mean()), 4), se=round(se, 4), z=round(float(x.mean() / se), 2) if se and se > 0 else None, n=int(len(x)))
    s = kind == "kf"
    for oi, n in enumerate(names):
        x = OBJ[s, 1, oi] - OBJ[s, 0, oi]; x = x[np.isfinite(x)]
        res["per_object_kf"][n] = dict(baseline=round(float(np.nanmean(OBJ[s, 0, oi])), 3) if np.isfinite(OBJ[s, 0, oi]).any() else None,
                                       compo=round(float(np.nanmean(OBJ[s, 1, oi])), 3) if np.isfinite(OBJ[s, 1, oi]).any() else None,
                                       diff=round(float(x.mean()), 3) if len(x) else None, n=int(len(x)))
    p = res["diff"]["partner"]; t = res["table"]["partner"]
    res["g3"] = dict(i_psnr_common=bool(p["psnr_common"]["diff"] >= -0.5 and p["psnr_common"]["diff"] >= -2 * p["psnr_common"]["se"]),
                     ii_hit_share=bool(t["compo"]["hit_share_R"] >= t["baseline"]["hit_share_R"] - 0.01),
                     iii_psnr_union=bool(p["psnr_union_black"]["diff"] >= -0.5))
    res["g3"]["pass"] = all(res["g3"].values())
    wjson(OUT / "judge" / f"photo_s{seed}.json", res); print(json.dumps({k: res[k] for k in ("n_frames", "table", "diff", "g3")}, indent=1))


if __name__ == "__main__":
    main()

#!/usr/bin/env python3
"""compo2 G3 (CPU): photo ruler of compo/c8_photo.py (imported: Map, psnr, vmask; rule unchanged: ray-cast 960x540, nearest texel,
area-downsample to 480x270, ba2 poses, valid-undistort mask eroded 7 px, R slab test), same frames (24 desk kf + the 34 desk-window
partner frames = held out). Every map is rendered once per frame; metrics are computed per PAIR (ref, map) exactly like c8
(common = hit by both, union = hit by either with misses black, hit_share_R per map). Refs: B_tx (primary), B_w9, P_tx.
Gate per arm (GATE.md G3): <arm>_acc vs B_tx on partner frames: (i) psnr_common diff >= -0.5 and >= -2 se, (ii) hit_share >= ref - 0.01,
(iii) psnr_union_black diff >= -0.5. Per-object PSNR on seg2 masks (kf only).
out: judge/photo2.json, judge/photo2_perframe.npz, judge/side_<frame>.jpg (photo | current mesh w9 | M1 v2 | M2 | M3, *_all maps)"""
import json

import cv2
import numpy as np

from c2common import NAMES, OUT1, OUT2, now, wjson
import c8_photo as J  # noqa: E402
from common import REC_IMG, POSES_ALL, cams, KF_LO, KF_HI  # noqa: E402

COLS = ["hit_share_R", "psnr_common", "psnr_union_black"]


def main():
    (OUT2 / "judge").mkdir(exist_ok=True)
    maps = {"B_w9": OUT1 / "tex_121801_baselineR.glb"}
    for t in ["Btx", "Ptx", "m1_all", "m1v2_all", "m2_all", "m3_s0_all", "m1_acc", "m1v2_acc", "m2_acc", "m3_s0_acc", "final"]:
        p = OUT2 / f"tex_121801_compo2_{t}.glb"
        if p.exists():
            maps[t.replace("Btx", "B_tx").replace("Ptx", "P_tx")] = p
    names = list(maps); M = {n: J.Map(p) for n, p in maps.items()}
    refs = ["B_tx", "B_w9", "P_tx"]; pairs = [(r, n) for r in refs for n in names if n != r and n not in ("B_w9",) and not (r == "P_tx" and n == "B_tx")]
    kf, Tk, K, (W, H), c = cams(); w, h = W // 2, H // 2
    vm = cv2.resize(J.vmask(c, W, H).astype(np.uint8), (w, h), interpolation=cv2.INTER_NEAREST).astype(bool)
    reg = json.loads((OUT1 / "region.json").read_text()); lo, hi = np.array(reg["lo"]), np.array(reg["hi"])
    PA = np.load(POSES_ALL); TF = {int(f): PA["T"][i] for i, f in enumerate(PA["frames"]) if PA["src"][i] == "ba"}
    kfs = set(int(x) for x in kf)
    fr = [(k, "kf") for k in reg["kf"]] + [(f, "partner") for f in sorted(TF) if KF_LO <= f <= KF_HI and f not in kfs]
    fr = [(f, t) for f, t in fr if (REC_IMG / f"{f:05d}.jpg").exists() and f in TF]
    partners = [f for f, t in fr if t == "partner"]; side_fr = sorted({min(partners, key=lambda x: abs(x - s)) for s in (2558, 2599, 2620, 2647)})
    uf, vf = np.meshgrid(np.arange(W) + 0.5, np.arange(H) + 0.5)
    ray = np.stack([(uf - K[0, 2]) / K[0, 0], (vf - K[1, 2]) / K[1, 1], np.ones_like(uf)], -1).reshape(-1, 3)
    HS = np.full((len(fr), len(names)), np.nan); PC = np.full((len(fr), len(pairs), 2), np.nan); PU = np.full((len(fr), len(pairs), 2), np.nan)
    OBJ = np.full((len(fr), len(pairs), 2, len(NAMES)), np.nan)
    for fi, (f, kind) in enumerate(fr):
        T = TF[f]; gt = cv2.resize(cv2.imread(str(REC_IMG / f"{f:05d}.jpg")), (w, h), interpolation=cv2.INTER_AREA).astype(np.float64) / 255
        d = ray @ T[:3, :3].T; o = T[:3, 3]
        with np.errstate(divide="ignore", invalid="ignore"):
            t1 = (lo - o) / d; t2 = (hi - o) / d
        tmin = np.nanmax(np.minimum(t1, t2), 1); tmax = np.nanmin(np.maximum(t1, t2), 1)
        inR = cv2.resize(((tmax >= np.maximum(tmin, 0)).reshape(H, W)).astype(np.float32), (w, h), interpolation=cv2.INTER_AREA) > 0.99
        den = (inR & vm).sum(); ims, hits, full = {}, {}, {}
        for n in names:
            im, ht, _ = M[n].render(T, ray, H, W); ims[n] = cv2.resize(im, (w, h), interpolation=cv2.INTER_AREA).astype(np.float64) / 255
            hits[n] = (cv2.resize(ht.astype(np.float32), (w, h), interpolation=cv2.INTER_AREA) > 0.99) & vm; full[n] = im
            HS[fi, names.index(n)] = (hits[n] & inR).sum() / max(den, 1)
        L = cv2.resize(cv2.imread(str(OUT1 / "seg2/labels" / f"{f:05d}.png"), 0), (w, h), interpolation=cv2.INTER_NEAREST) if kind == "kf" else None
        for pi, (r, n) in enumerate(pairs):
            com = hits[r] & hits[n]; uni = hits[r] | hits[n]
            for j, m in enumerate((r, n)):
                PC[fi, pi, j] = J.psnr(ims[m], gt, com); PU[fi, pi, j] = J.psnr(np.where(hits[m][..., None], ims[m], 0), gt, uni)
                if L is not None:
                    for oi in range(len(NAMES)):
                        OBJ[fi, pi, j, oi] = J.psnr(ims[m], gt, com & (L == oi + 1))
        if f in side_fr:
            ph = cv2.imread(str(REC_IMG / f"{f:05d}.jpg")); tiles = []
            for lab, n in (("photo", None), ("current mesh (w9)", "B_w9"), ("M1 v2 hull", "m1v2_all"), ("M2 primitives", "m2_all"), ("M3 TRELLIS locked", "m3_s0_all")):
                t = (ph if n is None else full.get(n, np.zeros_like(ph))).copy(); t = cv2.resize(t, (480, 270), interpolation=cv2.INTER_AREA)
                cv2.putText(t, lab, (8, 22), 0, 0.6, (0, 255, 255), 2); tiles.append(t)
            cv2.imwrite(str(OUT2 / "judge" / f"side_{f}.jpg"), np.hstack(tiles), [cv2.IMWRITE_JPEG_QUALITY, 88])
        if fi % 10 == 0:
            print(fi, len(fr), f, kind, flush=True)
    kind = np.array([k for _, k in fr]); frames = np.array([f for f, _ in fr])
    np.savez_compressed(OUT2 / "judge/photo2_perframe.npz", HS=HS, PC=PC, PU=PU, OBJ=OBJ, names=names, pairs=np.array(pairs), frames=frames, kind=kind)
    res = dict(made=now(), rules=__doc__, maps={n: str(p) for n, p in maps.items()}, n_frames={k: int((kind == k).sum()) for k in ("kf", "partner")},
               side_frames=side_fr, hit_share={}, pairs={}, per_object_kf={})
    for k in ("kf", "partner"):
        s = kind == k; res["hit_share"][k] = {n: round(float(np.nanmean(HS[s, i])), 4) for i, n in enumerate(names)}
    def dstat(x):
        x = x[np.isfinite(x)]; se = float(x.std(ddof=1) / np.sqrt(len(x))) if len(x) > 1 else np.nan
        return dict(diff=round(float(x.mean()), 4), se=round(se, 4), z=round(float(x.mean() / se), 2) if se and se > 0 else None, n=int(len(x)))
    for pi, (r, n) in enumerate(pairs):
        key = f"{n}_vs_{r}"; e = {}
        for k in ("kf", "partner"):
            s = kind == k; ri, ni = names.index(r), names.index(n)
            e[k] = dict(psnr_common=dict(ref=round(float(np.nanmean(PC[s, pi, 0])), 4), map=round(float(np.nanmean(PC[s, pi, 1])), 4), **dstat(PC[s, pi, 1] - PC[s, pi, 0])),
                        psnr_union_black=dict(ref=round(float(np.nanmean(PU[s, pi, 0])), 4), map=round(float(np.nanmean(PU[s, pi, 1])), 4), **dstat(PU[s, pi, 1] - PU[s, pi, 0])),
                        hit_share_R=dict(ref=round(float(np.nanmean(HS[s, ri])), 4), map=round(float(np.nanmean(HS[s, ni])), 4), **dstat(HS[s, ni] - HS[s, ri])))
        p = e["partner"]
        e["g3"] = dict(i_psnr_common=bool(p["psnr_common"]["diff"] >= -0.5 and p["psnr_common"]["diff"] >= -2 * p["psnr_common"]["se"]),
                       ii_hit_share=bool(p["hit_share_R"]["map"] >= p["hit_share_R"]["ref"] - 0.01), iii_psnr_union=bool(p["psnr_union_black"]["diff"] >= -0.5))
        e["g3"]["pass"] = all(e["g3"].values()); res["pairs"][key] = e
        s = kind == "kf"; res["per_object_kf"][key] = {}
        for oi, nm in enumerate(NAMES):
            x = OBJ[s, pi, 1, oi] - OBJ[s, pi, 0, oi]; x = x[np.isfinite(x)]
            res["per_object_kf"][key][nm] = dict(diff=round(float(x.mean()), 3) if len(x) else None, n=int(len(x)))
        print(key, "partner", p["psnr_common"]["diff"], p["psnr_common"]["se"], p["psnr_union_black"]["diff"], p["hit_share_R"]["map"] - p["hit_share_R"]["ref"], e["g3"]["pass"], flush=True)
    wjson(OUT2 / "judge/photo2.json", res)


if __name__ == "__main__":
    main()

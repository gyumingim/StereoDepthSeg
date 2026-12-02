#!/usr/bin/env python3
"""realism_20261129 c05m (2026-12-01): per-keyframe MapAnything depth (facebook/map-anything, CC-BY-NC 4.0 = research use only).

Multi-view windows over the keyframes in kf order. Inputs per view: keyframe image (DUMP/img/<kf>.png, 960x540), our Kr intrinsics,
our BA poses (cams.npz T = cam->world, OpenCV; passed relative to the window's first view), metric flag, and optionally FFS depth
(ffsonly_ba2/fused F == 1, finite, Z > 0.05; everything else 0 = "no depth" for the model).
Model resolution 518x294 (MapAnything's own 16:9 mapping); image resized with INTER_AREA, intrinsics scaled per axis
(pixel-centre convention), FFS depth resized with INTER_NEAREST (0 stays 0).  infer(): library defaults (bf16 amp, apply_mask,
mask_edges, memory_efficient_inference).  Output depth_z upsampled back to 960x540 bilinearly; a pixel is valid only where the
bilinear-resized model mask is >= 0.999 (no mixing with masked pixels).
Window metric anchor (default on, --no-anchor off): smoke test showed MapAnything output ~4-5 % larger than the FFS depth it was GIVEN;
one scale per window = 1 / median(MA / FFS_input) over the window's input-depth px (only the visible half when hiding) multiplies
every view of that window before blending (scales in meta).
Windows: size N, stride N/2 (50 % overlap; last window aligned to the end), so most keyframes are predicted twice.
Blend: per pixel weighted mean of the valid predictions, weight = triangular in the window position
w = 1 - |p - (N-1)/2| / ((N-1)/2 + 1)  (centre views count most, window edges least); a pixel valid in only one window takes that one.
--hide rand|block: hide (set to 0) the "other half" of the FFS-valid pixels exactly as r_c05b3_depthq.py splits them
  (rand: rng(kf).random(n) < 0.5 kept over np.nonzero order of the FFS-only mask ff (NOT the c05b3 mask, which also needed model validity; the c05m scorer uses this same split); block: 32-px checkerboard ((y//32 + x//32) % 2 == 0 kept)).
--exclude FILE: those keyframes are removed from the sequence before windowing (never an input), output Z all NaN.
OUT/<kf>.npz: Z float32 (m, NaN invalid), C float16 (blended confidence), NW uint8 (number of windows that gave a valid value).
  ~/scanner/mapany_venv/bin/python r_mapany.py DUMP OUT [--win 16] [--hide none|rand|block] [--no-depth] [--exclude FILE]
                                                [--smoke START] [--model facebook/map-anything]
"""
import argparse, json, sys, time
from pathlib import Path

import cv2
import numpy as np

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE.parent / "gsplat"))
V2 = HERE.parent / "runs/gsmap_20261125_121801_v2"; FUSED = Path(__import__("os").environ.get("MAPANY_FFS_DIR") or V2 / "ffsonly_ba2/fused")  # c05m2: env override (unset = c05m behaviour)
MW, MH = 518, 294
REV = "a1d87e9086706fb9974f3be5a3e3a0ca5401c5aa"


def ffs_input(i, hide):
    f = np.load(FUSED / f"{i:05d}.npz"); Z = f["Z"].astype(np.float64); F = f["F"]
    ff = (F == 1) & np.isfinite(Z) & (Z > 0.05)
    if hide != "none":
        ys, xs = np.nonzero(ff)
        keep = (np.random.default_rng(int(i)).random(len(ys)) < 0.5) if hide == "rand" else (((ys // 32 + xs // 32) % 2) == 0)
        ff = np.zeros_like(ff); ff[ys[keep], xs[keep]] = True
    return np.where(ff, Z, 0.0).astype(np.float32), int(ff.sum())


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("dump"); ap.add_argument("out"); ap.add_argument("--win", type=int, default=16)
    ap.add_argument("--hide", default="none", choices=["none", "rand", "block"]); ap.add_argument("--no-depth", action="store_true")
    ap.add_argument("--exclude", default=""); ap.add_argument("--smoke", type=int, default=-1)
    ap.add_argument("--model", default="facebook/map-anything"); ap.add_argument("--no-anchor", dest="anchor", action="store_false")
    a = ap.parse_args()
    import torch
    from mapanything.models import MapAnything
    from uniception.models.encoders.image_normalizations import IMAGE_NORMALIZATION_DICT
    t0 = time.time(); dump, out = Path(a.dump), Path(a.out); out.mkdir(parents=True, exist_ok=True)
    c = np.load(dump / "cams.npz"); kf_all = c["kf"].astype(int); T = c["T"].astype(np.float64); K = c["Kr"].astype(np.float64)
    W, H = [int(v) for v in c["size"]]; assert np.all(np.diff(kf_all) > 0)
    excl = {int(x) for x in Path(a.exclude).read_text().split()} if a.exclude else set()
    seq = [ci for ci, i in enumerate(kf_all) if int(i) not in excl]; L = len(seq); N = min(a.win, L); step = max(N // 2, 1)
    starts = list(range(0, max(L - N, 0) + 1, step))
    if starts[-1] != L - N:
        starts.append(L - N)
    if a.smoke >= 0:
        starts = [a.smoke]
    sx, sy = MW / W, MH / H
    Km = K.copy(); Km[0, 0] *= sx; Km[1, 1] *= sy; Km[0, 2] = (K[0, 2] + 0.5) * sx - 0.5; Km[1, 2] = (K[1, 2] + 0.5) * sy - 0.5
    nrm = IMAGE_NORMALIZATION_DICT["dinov2"]; mean = np.array(nrm.mean, np.float32); std = np.array(nrm.std, np.float32)
    m = MapAnything.from_pretrained(a.model, revision=REV if a.model == "facebook/map-anything" else None).to("cuda").eval()
    t_load = time.time() - t0
    acc = {}; done = 0; per = []; nin = []; wdis = []; scales = []

    def flush(upto):  # write every sequence position < upto that no later window touches
        nonlocal done
        for p in sorted(k for k in acc if k < upto):
            sw, swz, swc, nw = acc.pop(p); i = int(kf_all[seq[p]])
            Z = np.where(sw > 0, swz / np.maximum(sw, 1e-12), np.nan).astype(np.float32)
            np.savez_compressed(out / f"{i:05d}.npz", Z=Z, C=(swc / np.maximum(sw, 1e-12)).astype(np.float16), NW=nw)
            done += 1

    wpos = np.arange(N); wgt = 1 - np.abs(wpos - (N - 1) / 2) / ((N - 1) / 2 + 1)
    for wi, s in enumerate(starts):
        idx = seq[s:s + N]; T0inv = np.linalg.inv(T[idx[0]]); views = []; zin = []
        for ci in idx:
            i = int(kf_all[ci]); im = cv2.cvtColor(cv2.imread(str(dump / "img" / f"{i:05d}.png")), cv2.COLOR_BGR2RGB)
            im = (cv2.resize(im, (MW, MH), interpolation=cv2.INTER_AREA).astype(np.float32) / 255 - mean) / std
            v = dict(img=torch.from_numpy(im).permute(2, 0, 1)[None], data_norm_type=["dinov2"],
                     intrinsics=torch.from_numpy(Km.astype(np.float32))[None],
                     camera_poses=torch.from_numpy((T0inv @ T[ci]).astype(np.float32))[None],
                     is_metric_scale=torch.tensor([True]))
            if not a.no_depth:
                Zi, n = ffs_input(i, a.hide); nin.append(n); zin.append(Zi)
                v["depth_z"] = torch.from_numpy(cv2.resize(Zi, (MW, MH), interpolation=cv2.INTER_NEAREST))[None]
            views.append(v)
        torch.cuda.synchronize(); t1 = time.time()
        with torch.no_grad():
            pr = m.infer(views)
        torch.cuda.synchronize(); per.append(time.time() - t1)
        outs = []
        for k, (ci, p) in enumerate(zip(idx, pr)):
            pos = s + k
            d = p["depth_z"][0, ..., 0].float().cpu().numpy(); mk = p["mask"][0, ..., 0].float().cpu().numpy()
            cf = p["conf"][0].float().cpu().numpy()
            d = cv2.resize(np.where(mk > 0.5, d, 0).astype(np.float32), (W, H), interpolation=cv2.INTER_LINEAR)
            mk = cv2.resize(mk.astype(np.float32), (W, H), interpolation=cv2.INTER_LINEAR) >= 0.999
            cf = cv2.resize(cf.astype(np.float32), (W, H), interpolation=cv2.INTER_LINEAR)
            ok = mk & np.isfinite(d) & (d > 0); outs.append((pos, d, ok, cf))
        # window metric anchor: one scale per window = median(FFS input / MA) over the window's INPUT depth px (visible half only when hiding)
        sc = 1.0
        if not a.no_depth and a.anchor:
            rr = np.concatenate([d[ok & (zi > 0)] / zi[ok & (zi > 0)] for (_, d, ok, _), zi in zip(outs, zin)])
            sc = float(1.0 / np.median(rr)) if len(rr) > 1000 else 1.0
        scales.append(sc)
        for k, (pos, d, ok, cf) in enumerate(outs):
            d = d * sc
            if pos not in acc:
                acc[pos] = [np.zeros((H, W)), np.zeros((H, W)), np.zeros((H, W)), np.zeros((H, W), np.uint8)]
            A = acc[pos]
            if A[0].max() > 0:  # overlap: record disagreement with the earlier window (relative, on pixels valid in both)
                both = ok & (A[0] > 0); zp = A[1][both] / A[0][both]
                if both.sum() > 1000:
                    wdis.append(float(np.median(np.abs(d[both] - zp) / zp)))
            w = wgt[k] * ok; A[0] += w; A[1] += w * np.where(ok, d, 0); A[2] += w * cf; A[3] += ok.astype(np.uint8)
        nxt = starts[wi + 1] if wi + 1 < len(starts) else L
        flush(nxt)
        if wi % 5 == 0 or a.smoke >= 0:
            print(f"win {wi + 1}/{len(starts)} start {s} {per[-1]:.1f}s gpu_max {torch.cuda.max_memory_allocated() / 2**30:.2f} GB "
                  f"scale {sc:.4f} written {done} {time.time() - t0:.0f}s", flush=True)
    flush(10**9)
    if a.smoke < 0:
        for i in kf_all:
            if int(i) in excl:
                np.savez_compressed(out / f"{int(i):05d}.npz", Z=np.full((H, W), np.nan, np.float32), C=np.zeros((H, W), np.float16),
                                    NW=np.zeros((H, W), np.uint8))
    meta = dict(model=a.model, revision=REV, license="CC-BY-NC-4.0 (research use only)", script=__file__, rules=__doc__,
                made=time.strftime("%F %T"), dump=str(dump), fused=str(FUSED), win=N, stride=step, n_windows=len(starts),
                hide=a.hide, depth_input=not a.no_depth, exclude=a.exclude, n_excluded=len(excl), n_seq=L, model_res=[MW, MH],
                n_written=done, anchor=bool(a.anchor and not a.no_depth),
                window_scale_median=float(np.median(scales)), window_scale_p10_p90=[float(np.percentile(scales, 10)), float(np.percentile(scales, 90))], runtime_s=round(time.time() - t0, 1), load_s=round(t_load, 1),
                per_window_s_median=round(float(np.median(per)), 2), per_window_s_first=round(per[0], 2),
                ffs_input_px_median=float(np.median(nin)) if nin else None,
                overlap_disagreement_median_rel=float(np.median(wdis)) if wdis else None,
                overlap_disagreement_p90_rel=float(np.percentile(wdis, 90)) if wdis else None,
                gpu_max_alloc_gb=round(torch.cuda.max_memory_allocated() / 2**30, 2),
                gpu_max_reserved_gb=round(torch.cuda.max_memory_reserved() / 2**30, 2), torch=torch.__version__)
    (out / "meta.json").write_text(json.dumps(meta, indent=1))
    print(json.dumps({k: v for k, v in meta.items() if k != "rules"}), flush=True)


if __name__ == "__main__":
    import gpu_guard
    o = sys.argv[2]
    with gpu_guard.job("realism mapany " + o, out_dir=o, torch_cap=True):
        main()

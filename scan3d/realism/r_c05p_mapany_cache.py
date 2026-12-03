#!/usr/bin/env python3
"""realism_20261129 c05p step 2a (2026-12-03): masked-run conditioned MapAnything for the c05p honesty test (GATE: runs/realism_20261129/c05p/GATE.md).
MapAnything = facebook/map-anything rev a1d87e90 (CC-BY-NC 4.0, research use only / 연구용(비상업)).

Exactly the c05h protocol (r_c05h_honesty.py: same 20 targets, window 32, preprocessing, hide masks rand20 / blk64 / blk64w, window anchor)
plus mode blk128w (2 random 128 px grid cells with >= 6000 FFS px, rng 9999 + kf, hidden surface also removed from every other window
view's FFS like blk64w).  Hidden target FFS px are never a MapAnything input.  Per target x mode it saves CACHE/<kf>_<mode>.npz:
  H    bool 540x960  hidden target FFS px
  Zma  float32 960x540 anchored MapAnything depth (bilinear up, NaN invalid)   = method B before the fit
  Zn   float32 294x518 anchored MapAnything depth at model res (0 invalid)     = PromptDA prompt
  sc, t_win (s, one 32-view window), n_hidden
  ~/scanner/mapany_venv/bin/python r_c05p_mapany_cache.py CACHE_DIR
"""
import json, sys, time
from pathlib import Path

import cv2
import numpy as np

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE.parent / "gsplat")); sys.path.insert(0, str(HERE))
from r_c05m2_honesty import ffs, backproject, project, FUSED, DUMP, MW, MH, REV, WIN, NT  # noqa: E402

MODES = ["rand20", "blk64", "blk64w", "blk128w"]


def hide_mask(md, i, mt):
    ys, xs = np.nonzero(mt)
    if md == "rand20":
        hid = np.random.default_rng(7777 + i).random(len(ys)) < 0.2
    elif md in ("blk64", "blk64w"):
        gy, gx = ys // 64, xs // 64; cells, cnt = np.unique(gy * 100 + gx, return_counts=True)
        ok_c = cells[cnt >= 1500]; pick = np.random.default_rng(8888 + i).choice(ok_c, size=min(4, len(ok_c)), replace=False)
        hid = np.isin(gy * 100 + gx, pick)
    else:  # blk128w
        gy, gx = ys // 128, xs // 128; cells, cnt = np.unique(gy * 100 + gx, return_counts=True)
        ok_c = cells[cnt >= 6000]; pick = np.random.default_rng(9999 + i).choice(ok_c, size=min(2, len(ok_c)), replace=False)
        hid = np.isin(gy * 100 + gx, pick)
    H_ = np.zeros_like(mt); H_[ys[hid], xs[hid]] = True
    return H_, ys, xs, hid


def main():
    out = Path(sys.argv[1]); out.mkdir(parents=True, exist_ok=True); t0 = time.time()
    import torch
    from mapanything.models import MapAnything
    from uniception.models.encoders.image_normalizations import IMAGE_NORMALIZATION_DICT
    c = np.load(DUMP / "cams.npz"); kf = c["kf"].astype(int); T = c["T"].astype(np.float64); K = c["Kr"].astype(np.float64)
    W, H = [int(v) for v in c["size"]]; L = len(kf)
    sx, sy = MW / W, MH / H
    Km = K.copy(); Km[0, 0] *= sx; Km[1, 1] *= sy; Km[0, 2] = (K[0, 2] + 0.5) * sx - 0.5; Km[1, 2] = (K[1, 2] + 0.5) * sy - 0.5
    nrm = IMAGE_NORMALIZATION_DICT["dinov2"]; mean = np.array(nrm.mean, np.float32); std = np.array(nrm.std, np.float32)
    cand = [ci for ci in range(L) if ffs(kf[ci])[1].sum() >= 30000]
    tg = [cand[int(round(x))] for x in np.linspace(0, len(cand) - 1, NT)]
    prev = json.loads((HERE.parent / "runs/realism_20261129/c05h/honesty.json").read_text())["targets"]
    assert [int(kf[ci]) for ci in tg] == prev, "targets differ from c05h honesty"
    import gpu_guard
    with gpu_guard.job("realism c05p mapany cache", out_dir=str(out), torch_cap=True):
        m = MapAnything.from_pretrained("facebook/map-anything", revision=REV).to("cuda").eval()

        def img(i):
            im = cv2.cvtColor(cv2.imread(str(DUMP / "img" / f"{i:05d}.png")), cv2.COLOR_BGR2RGB)
            return torch.from_numpy(((cv2.resize(im, (MW, MH), interpolation=cv2.INTER_AREA).astype(np.float32) / 255 - mean) / std)).permute(2, 0, 1)[None]

        def run(idx, depth):
            T0inv = np.linalg.inv(T[idx[0]]); views = []
            for k, ci in enumerate(idx):
                v = dict(img=img(int(kf[ci])), data_norm_type=["dinov2"], intrinsics=torch.from_numpy(Km.astype(np.float32))[None],
                         camera_poses=torch.from_numpy((T0inv @ T[ci]).astype(np.float32))[None], is_metric_scale=torch.tensor([True]))
                v["depth_z"] = torch.from_numpy(cv2.resize(depth[k], (MW, MH), interpolation=cv2.INTER_NEAREST))[None]
                views.append(v)
            torch.cuda.synchronize(); t1 = time.time()
            with torch.no_grad():
                pr = m.infer(views)
            torch.cuda.synchronize(); tw = time.time() - t1
            outs, nat = [], []
            for p in pr:
                d = p["depth_z"][0, ..., 0].float().cpu().numpy(); mk = p["mask"][0, ..., 0].float().cpu().numpy()
                nat.append(np.where(mk > 0.5, d, 0).astype(np.float32))
                d = cv2.resize(np.where(mk > 0.5, d, 0).astype(np.float32), (W, H), interpolation=cv2.INTER_LINEAR)
                mk = cv2.resize(mk.astype(np.float32), (W, H), interpolation=cv2.INTER_LINEAR) >= 0.999
                outs.append(np.where(mk & np.isfinite(d) & (d > 0), d, np.nan))
            return outs, nat, tw

        log = []
        for n, ci in enumerate(tg):
            s = min(max(ci - WIN // 2, 0), L - WIN); idx = list(range(s, s + WIN)); kt = idx.index(ci); i = int(kf[ci])
            Z, mt = ffs(i); ins = [ffs(int(kf[cj])) for cj in idx]
            for md in MODES:
                f = out / f"{i:05d}_{md}.npz"
                if f.exists():
                    continue
                H_, ys, xs, hid = hide_mask(md, i, mt); V_ = mt & ~H_
                depth = [np.where(mm, zz, 0.0).astype(np.float32) for zz, mm in ins]; depth[kt] = np.where(V_, Z, 0.0).astype(np.float32)
                if md.endswith("w"):
                    Pw = backproject(ys[hid], xs[hid], Z[ys[hid], xs[hid]], T[ci], K)
                    for k, cj in enumerate(idx):
                        if k == kt:
                            continue
                        zb, u, v, ok = project(Pw, T[cj], K, W, H); msk = np.zeros((H, W), np.uint8); msk[v[ok], u[ok]] = 1
                        msk = cv2.dilate(msk, np.ones((9, 9), np.uint8)).astype(bool); depth[k][msk] = 0
                cond, nat, tw = run(idx, depth)
                zin = np.concatenate([(cond[k][depth[k] > 0] / depth[k][depth[k] > 0]) for k in range(WIN)])
                zin = zin[np.isfinite(zin)]; sc = float(1.0 / np.median(zin)) if len(zin) > 1000 else 1.0
                np.savez_compressed(f, H=H_, Zma=(cond[kt] * sc).astype(np.float32), Zn=(nat[kt] * sc).astype(np.float32), sc=sc, t_win=tw,
                                    n_hidden=int(H_.sum()))
                log.append(dict(kf=i, mode=md, sc=sc, t_win=round(tw, 2), n_hidden=int(H_.sum())))
                print(f"{n + 1}/{len(tg)} kf {i} {md} hidden {int(H_.sum())} sc {sc:.4f} win {tw:.1f}s", flush=True)
        (out / "meta.json").write_text(json.dumps(dict(made=time.strftime("%F %T"), script=__file__, rules=__doc__, fused=str(FUSED), dump=str(DUMP),
                                                       revision=REV, targets=[int(kf[ci]) for ci in tg], modes=MODES, win=WIN, log=log,
                                                       runtime_s=round(time.time() - t0, 1),
                                                       gpu_max_alloc_gb=round(torch.cuda.max_memory_allocated() / 2**30, 2)), indent=1))
        print("CACHEDONE", flush=True)


if __name__ == "__main__":
    main()

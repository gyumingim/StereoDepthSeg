#!/usr/bin/env python3
"""realism_20261129 c05p step 2b (2026-12-03): HONESTY + EDGE + BA-EMPTY test of depth-completion fills (no training).
GATE (rules written before this ran, incl. AMENDMENT 1): runs/realism_20261129/c05p/GATE.md.

Methods (every one finished with r_fuse_moge_b.robust_fit on the target's VISIBLE FFS px = what the fuse does to any fill depth):
  A   MoGe-3 vitg (inputs/depth_moge3_vitg)                                                   (= c05b3r)
  B   conditioned MapAnything, masked run (c05p/ma_cache from r_c05p_mapany_cache.py)          (= c05m2 / c05h ma_cond_fit)
  C   PromptDA-L (DepthAnything/PromptDA git 9161547, weights depth-anything/prompt-depth-anything-vitl, Apache-2.0):
      prompt = B (960x540, NaN nearest-filled, INTER_AREA to 518x294 = MapAnything model res), image = RGB INTER_AREA to 952x532
      (multiple of 14), output bilinear back to 960x540.
  D1  Prior Depth Anything v1.1 (SpatialVision/Prior-Depth-Anything git 8c029cb, vitb conditioned + vitb frozen DAv2, Apache-2.0):
      prior = visible FFS (0 = missing), full-res RGB, defaults (K 5, no pattern, double_global False). torch_cluster.knn = repo shim
      gsmap/dc_shim (scipy cKDTree, as on 11-27).
  D2  as D1 with geometric = our MoGe-3 vitg depth (PriorDA 'geometric' input replaces its DAv2-B prediction).
Honesty: 20 targets x 4 modes (rand20, blk64, blk64w, blk128w), hidden px from the cache; scored px = hidden px valid for every method.
Flying-pixel ratio, boundary F1: see GATE.md.  BA-empty (AMENDMENT 1): all keyframes with w5 sparse points, full FFS inputs, scored on
FFS-empty px inside the 7x7-eroded undistortion mask (gsm_dc.py Ctx.vmask), B = production inputs/depth_mapany_cond.
Raw full-input outputs of C / D1 / D2 for all keyframes are saved to c05p/full_<m>/<kf>.npz (Z float32) for step 3.
  ~/scanner/dc_venv/bin/python -I r_c05p_honesty.py OUT.json
"""
import json, os, sys, time
from pathlib import Path

import cv2
import numpy as np

HERE = Path(__file__).resolve().parent
S = HERE.parent; V2 = S / "runs/gsmap_20261125_121801_v2"; R = S / "runs/realism_20261129"; C5 = R / "c05p"
FUSED = V2 / "ffsonly_ba3/fused"; DUMP = V2 / "ba_partners2/run/dump_ba"; VITG = R / "inputs/depth_moge3_vitg"
MACOND = R / "inputs/depth_mapany_cond"; SPARSE = V2 / "w5/sparse"; CACHE = C5 / "ma_cache"
PDA_SRC = Path.home() / "scanner/dc_src/PromptDA"; PRI_SRC = Path.home() / "scanner/dc_src/Prior-Depth-Anything"
PDA_CKPT = Path.home() / "scanner/models_dc/promptda_vitl/model.ckpt"; PRI_W = Path.home() / "scanner/models_dc/priorda_v1_1"
MODES = ["rand20", "blk64", "blk64w", "blk128w"]; METHODS = ["A", "B", "C", "D1", "D2"]; AISLE = set(range(314, 332))
sys.path.insert(0, str(S / "gsplat")); sys.path.insert(0, str(S / "gsmap/dc_shim"))
sys.path.insert(0, str(PDA_SRC)); sys.path.insert(0, str(PRI_SRC))


def robust_fit(Zm, Z):  # verbatim r_fuse_moge_b.robust_fit
    a = float(np.median(Z / Zm)); b = 0.0
    r0 = (a * Zm - Z) / Z; med0 = float(np.median(np.abs(r0)))
    k = np.abs(r0) <= np.quantile(np.abs(r0), 0.8); x, y = Zm[k], Z[k]
    for _ in range(6):
        r = (a * x + b - y) / y; d = max(1.345 * 1.4826 * float(np.median(np.abs(r - np.median(r)))), 0.005)
        w = np.minimum(1.0, d / np.maximum(np.abs(r), 1e-12)) / y ** 2
        A = np.stack([x, np.ones_like(x)], 1); AtW = A.T * w
        a, b = [float(v) for v in np.linalg.solve(AtW @ A, AtW @ y)]
    return a, b, med0, float(np.median(np.abs((a * Zm + b - Z) / Z)))


def ffs(i):
    f = np.load(FUSED / f"{i:05d}.npz"); Z = f["Z"].astype(np.float64)
    return Z, (f["F"] == 1) & np.isfinite(Z) & (Z > 0.05)


def nnfill(D):
    ok = np.isfinite(D) & (D > 0)
    if ok.all():
        return D.astype(np.float32)
    _, lab = cv2.distanceTransformWithLabels((~ok).astype(np.uint8), cv2.DIST_L2, 5, labelType=cv2.DIST_LABEL_PIXEL)
    lut = np.zeros(lab.max() + 1, np.float32); lut[lab[ok]] = D[ok]; return lut[lab]


def fit_to(P, Z, vis):
    vv = vis & np.isfinite(P) & (P > 0.05)
    if vv.sum() < 2000:
        return np.full_like(P, np.nan, dtype=np.float64)
    a, b, _, _ = robust_fit(P[vv].astype(np.float64), Z[vv]); return a * P.astype(np.float64) + b


def ratio3(D, valid, k=3):
    mx = cv2.dilate(np.where(valid, D, 0).astype(np.float32), np.ones((k, k), np.uint8))
    mn = cv2.erode(np.where(valid, D, 1e9).astype(np.float32), np.ones((k, k), np.uint8))
    return mx, mn


class Models:
    def __init__(s, dev="cuda"):
        s.dev = dev; s.m = None; s.kind = None

    def load(s, kind):
        import torch
        s.m = None; torch.cuda.empty_cache()
        if kind == "C":
            from promptda.promptda import PromptDA
            s.m = PromptDA(encoder="vitl", ckpt_path=str(PDA_CKPT)).to(s.dev).eval()
        else:
            from prior_depth_anything import PriorDepthAnything
            s.m = PriorDepthAnything(device="cuda:0", version="1.1", mde_dir=str(PRI_W), ckpt_dir=str(PRI_W), frozen_model_size="vitb",
                                     conditioned_model_size="vitb")
        s.kind = kind

    def run(s, rgb, prompt=None, prior=None, geo=None):
        import torch
        H, W = rgb.shape[:2]
        with torch.no_grad():
            if s.kind == "C":
                im = cv2.resize(rgb, (952, 532), interpolation=cv2.INTER_AREA).astype(np.float32) / 255
                pr = cv2.resize(nnfill(prompt), (518, 294), interpolation=cv2.INTER_AREA)
                x = torch.from_numpy(im).permute(2, 0, 1)[None].to(s.dev); p = torch.from_numpy(pr)[None, None].to(s.dev)
                d = s.m.predict(x, p)[0, 0].float().cpu().numpy()
                return cv2.resize(d, (W, H), interpolation=cv2.INTER_LINEAR)
            g = None if geo is None else nnfill(geo)
            out = s.m.infer_one_sample(image=np.ascontiguousarray(rgb), prior=np.ascontiguousarray(prior.astype(np.float32)), geometric=g,
                                       double_global=False, visualize=False)
            out = out.float().cpu().numpy(); assert out.shape == (H, W), out.shape
            return out


def main():
    out = Path(sys.argv[1]); t0 = time.time()
    import torch, gpu_guard, warnings
    warnings.filterwarnings("ignore")
    c = np.load(DUMP / "cams.npz"); kf = c["kf"].astype(int); W, H = [int(v) for v in c["size"]]
    mx, my = cv2.initUndistortRectifyMap(c["K"], c["dist"], None, c["Kr"], (W, H), cv2.CV_32FC1)
    vmask = cv2.erode(((mx >= 0) & (mx <= W - 1) & (my >= 0) & (my <= H - 1)).astype(np.uint8), np.ones((7, 7), np.uint8)).astype(bool)
    cm = json.loads((CACHE / "meta.json").read_text()); targets = cm["targets"]
    assert targets == json.loads((R / "c05h/honesty.json").read_text())["targets"]
    rgb_of = lambda i: cv2.cvtColor(cv2.imread(str(DUMP / "img" / f"{i:05d}.png")), cv2.COLOR_BGR2RGB)
    # honesty inputs
    cache = {(i, md): np.load(CACHE / f"{i:05d}_{md}.npz") for i in targets for md in MODES}
    ba_kf = [int(i) for i in kf if (SPARSE / f"{int(i):05d}.npz").exists()]
    pred = {m: {} for m in ["C", "D1", "D2"]}; timing = {}; vram = {}
    for m in ["C", "D1", "D2"]:
        (C5 / f"full_{m}").mkdir(parents=True, exist_ok=True)
    mdl = Models()
    with gpu_guard.job("realism c05p honesty", out_dir=str(out.parent), torch_cap=True):
        for m in ["C", "D1", "D2"]:
            mdl.load(m); torch.cuda.reset_peak_memory_stats(); ts = []
            for i in targets:
                rgb = rgb_of(i); Z, mt = ffs(i); Zv = np.load(VITG / f"{i:05d}.npz")["Z"]
                for md in MODES:
                    d = cache[(i, md)]; V_ = mt & ~d["H"]
                    torch.cuda.synchronize(); t1 = time.time()
                    pred[m][(i, md)] = mdl.run(rgb, prompt=d["Zma"], prior=np.where(V_, Z, 0.0), geo=Zv if m == "D2" else None).astype(np.float32)
                    torch.cuda.synchronize(); ts.append(time.time() - t1)
            print(f"{m} honesty runs done {np.median(ts):.3f}s/frame", flush=True)
            for n, i in enumerate(kf):   # full-input runs for BA-empty + step 3
                i = int(i); f = C5 / f"full_{m}" / f"{i:05d}.npz"
                if f.exists():
                    continue
                Z, mt = ffs(i)
                if m == "C":
                    Zb = np.load(MACOND / f"{i:05d}.npz")["Z"]
                    if not np.isfinite(Zb).any():
                        continue
                if mt.sum() < 2000 and m != "C":
                    continue
                rgb = rgb_of(i); torch.cuda.synchronize(); t1 = time.time()
                D = mdl.run(rgb, prompt=Zb if m == "C" else None, prior=np.where(mt, Z, 0.0),
                            geo=np.load(VITG / f"{i:05d}.npz")["Z"] if m == "D2" else None)
                torch.cuda.synchronize(); ts.append(time.time() - t1)
                np.savez_compressed(f, Z=D.astype(np.float32))
                if n % 50 == 0:
                    print(f"{m} full {n}/{len(kf)} {time.time() - t0:.0f}s", flush=True)
            timing[m] = dict(s_per_frame_median=round(float(np.median(ts)), 3), n=len(ts))
            vram[m] = round(torch.cuda.max_memory_allocated() / 2**30, 2)
            print(m, timing[m], vram[m], flush=True)
        mdl.m = None; torch.cuda.empty_cache()
    tw = [float(cache[k]["t_win"]) for k in cache]
    timing["B"] = dict(s_per_frame_median=round(float(np.median(tw)) / 32, 3), note="one 32-view MapAnything window / 32 (cache runs)")
    timing["A"] = dict(s_per_frame_median=json.loads((VITG / "meta.json").read_text())["per_frame_s_median"], note="from depth_moge3_vitg/meta.json (not re-measured)")
    timing["C"]["note"] = "PromptDA only; C also needs B"
    vram["A"] = json.loads((VITG / "meta.json").read_text())["gpu_max_alloc_gb"]; vram["B"] = cm["gpu_max_alloc_gb"]

    # ---------------- honesty metrics ----------------
    E = {md: {m: [] for m in METHODS} for md in MODES}
    FLY = {md: {m: [0, 0, 0, 0] for m in METHODS} for md in MODES}   # flying, counted (not-input), flying_all, counted_all
    F1 = {md: {m: [0, 0, 0, 0, 0, 0, 0, 0] for m in METHODS} for md in MODES}  # tp_p, np, tp_r, ng  (all FFS area) + same hidden-only
    per = []
    k9 = np.ones((9, 9), np.uint8); k7 = np.ones((7, 7), np.uint8)
    for i in targets:
        Z, mt = ffs(i); Zv = np.load(VITG / f"{i:05d}.npz")["Z"].astype(np.float64)
        mx3, mn3 = ratio3(Z, mt); edge = mt & (mx3 / np.maximum(mn3, 1e-6) > 1.05)
        band = cv2.dilate(edge.astype(np.uint8), k7).astype(bool)
        front = cv2.erode(np.where(mt, Z, 1e9).astype(np.float32), k9); back = cv2.dilate(np.where(mt, Z, 0).astype(np.float32), k9)
        okfb = band & (front < 1e8) & (back / np.maximum(front, 1e-6) > 1.05)
        Rr = cv2.erode(mt.astype(np.uint8), np.ones((3, 3), np.uint8)).astype(bool); gte = Rr & edge
        for md in MODES:
            d = cache[(i, md)]; H_ = d["H"]; V_ = mt & ~H_
            src = dict(A=Zv, B=d["Zma"].astype(np.float64), C=pred["C"][(i, md)], D1=pred["D1"][(i, md)], D2=pred["D2"][(i, md)])
            P = {m: fit_to(src[m], Z, V_ & np.isfinite(Zv)) for m in METHODS}
            allv = np.ones_like(mt)
            for m in METHODS:
                allv &= np.isfinite(P[m]) & (P[m] > 0.05)
            sc = H_ & allv; row = dict(kf=i, mode=md, n_hidden=int(H_.sum()), n_scored=int(sc.sum()))
            for m in METHODS:
                e = (np.abs(P[m][sc] - Z[sc]) / Z[sc]).astype(np.float32); E[md][m].append(e); row[m] = round(float(np.median(e)), 5)
                Pm = P[m]; off = (np.abs(Pm - front) / front > 0.03) & (np.abs(Pm - back) / np.maximum(back, 1e-6) > 0.03)
                cnt = okfb & allv & ~V_; cnta = okfb & allv
                FLY[md][m][0] += int((off & cnt).sum()); FLY[md][m][1] += int(cnt.sum())
                FLY[md][m][2] += int((off & cnta).sum()); FLY[md][m][3] += int(cnta.sum())
                pmx, pmn = ratio3(np.where(allv, Pm, 0), allv); pe = Rr & allv & (pmx / np.maximum(pmn, 1e-6) > 1.05)
                g = gte & allv
                dg = cv2.distanceTransform((~g).astype(np.uint8), cv2.DIST_L2, 3); dp = cv2.distanceTransform((~pe).astype(np.uint8), cv2.DIST_L2, 3)
                for off_, reg in ((0, np.ones_like(mt)), (4, H_)):
                    F1[md][m][off_ + 0] += int((pe & reg & (dg <= 2)).sum()); F1[md][m][off_ + 1] += int((pe & reg).sum())
                    F1[md][m][off_ + 2] += int((g & reg & (dp <= 2)).sum()); F1[md][m][off_ + 3] += int((g & reg).sum())
            per.append(row)
        print("scored", i, flush=True)

    def f1(v):
        p = v[0] / max(v[1], 1); r = v[2] / max(v[3], 1); return dict(P=round(p, 4), R=round(r, 4), F1=round(2 * p * r / max(p + r, 1e-9), 4))
    res = {}
    for md in MODES:
        res[md] = {}
        for m in METHODS:
            a = np.concatenate(E[md][m]); vm = [float(np.median(e)) for e in E[md][m] if len(e)]
            res[md][m] = dict(pooled_median=float(np.median(a)), pooled_p90=float(np.percentile(a, 90)), median_of_view_medians=float(np.median(vm)),
                              n_px=int(len(a)), flying_ratio=FLY[md][m][0] / max(FLY[md][m][1], 1), flying_n=FLY[md][m][1],
                              flying_ratio_allband=FLY[md][m][2] / max(FLY[md][m][3], 1), f1_ffs_area=f1(F1[md][m][:4]), f1_hidden=f1(F1[md][m][4:]))
    fly_pooled = {m: sum(FLY[md][m][0] for md in MODES) / max(sum(FLY[md][m][1] for md in MODES), 1) for m in METHODS}

    # ---------------- BA-empty (AMENDMENT 1) ----------------
    BA = {m: {"all": [], "aisle": [], "targets": []} for m in METHODS}; BAg = {"all": [], "aisle": [], "targets": []}; ffs_ref = []
    idx_of = {int(i): n for n, i in enumerate(kf)}
    for i in ba_kf:
        Zb = np.load(SPARSE / f"{i:05d}.npz")["Z"]; Z, mt = ffs(i); okb = np.isfinite(Zb) & (Zb > 0)
        if okb.sum() == 0:
            continue
        ffs_ref.append(np.abs(Z[okb & mt] - Zb[okb & mt]) / Zb[okb & mt])
        bm = okb & ~mt & vmask
        if bm.sum() == 0 or mt.sum() < 2000:
            continue
        src = dict(A=np.load(VITG / f"{i:05d}.npz")["Z"], B=np.load(MACOND / f"{i:05d}.npz")["Z"])
        for m in ["C", "D1", "D2"]:
            f = C5 / f"full_{m}" / f"{i:05d}.npz"; src[m] = np.load(f)["Z"] if f.exists() else np.full((H, W), np.nan, np.float32)
        P = {m: fit_to(src[m], Z, mt) for m in METHODS}
        allv = bm.copy()
        for m in METHODS:
            allv &= np.isfinite(P[m]) & (P[m] > 0.05)
        if allv.sum() == 0:
            continue
        g = Zb[allv].astype(np.float64); keys = ["all"] + (["aisle"] if idx_of[i] in AISLE else []) + (["targets"] if i in targets else [])
        for k in keys:
            BAg[k].append(g)
        for m in METHODS:
            e = np.abs(P[m][allv] - g) / g
            for k in keys:
                BA[m][k].append(e)
    ba = {m: {k: (dict(median=float(np.median(np.concatenate(v))), p90=float(np.percentile(np.concatenate(v), 90)), n=int(sum(len(x) for x in v)))
                  if v else dict(n=0)) for k, v in BA[m].items()} for m in METHODS}
    fr = np.concatenate(ffs_ref); ba_ffs_ref = dict(median=float(np.median(fr)), p90=float(np.percentile(fr, 90)), n=int(len(fr)))

    # ---------------- verdict ----------------
    verdict = {}
    for m in ["B", "C", "D1", "D2"]:
        p90_ok = {md: bool(res[md][m]["pooled_p90"] <= 0.04) for md in MODES}
        fly_ok = bool(fly_pooled[m] <= fly_pooled["A"])
        ba_ok = bool(ba[m]["all"]["median"] <= ba["A"]["all"]["median"] and ba[m]["all"]["p90"] <= ba["A"]["all"]["p90"])
        verdict[m] = dict(p90_ok=p90_ok, flying_ok=fly_ok, ba_empty_ok=ba_ok, PASS=bool(all(p90_ok.values()) and fly_ok and ba_ok))
    new_pass = [m for m in ["C", "D1", "D2"] if verdict[m]["PASS"]]
    chosen = min(new_pass, key=lambda m: fly_pooled[m]) if new_pass else None
    J = dict(made=time.strftime("%F %T"), script=__file__, rules=__doc__, gate=str(C5 / "GATE.md"), fused=str(FUSED), dump=str(DUMP), vitg=str(VITG),
             macond=str(MACOND), sparse=str(SPARSE), cache=str(CACHE), targets=targets, modes=MODES,
             weights=dict(promptda=str(PDA_CKPT), priorda=str(PRI_W)), results=res, flying_pooled=fly_pooled, ba_empty=ba, ba_ffs_reference=ba_ffs_ref,
             n_ba_kf=len(BAg["all"]), timing=timing, vram_gb=vram, verdict=verdict, chosen=chosen, per_view=per, runtime_s=round(time.time() - t0, 1))
    out.write_text(json.dumps(J, indent=1))
    for md in MODES:
        print(md, " | ".join(f"{m} {res[md][m]['pooled_median']:.4f}/{res[md][m]['pooled_p90']:.4f} fly {res[md][m]['flying_ratio']:.3f} F1 {res[md][m]['f1_ffs_area']['F1']:.3f}/{res[md][m]['f1_hidden']['F1']:.3f}" for m in METHODS), flush=True)
    print("FLY", json.dumps({m: round(v, 4) for m, v in fly_pooled.items()}))
    print("BA", json.dumps({m: ba[m] for m in METHODS}), "ffs_ref", ba_ffs_ref)
    print("TIME", json.dumps(timing), "VRAM", json.dumps(vram))
    print("VERDICT", json.dumps(verdict), "CHOSEN", chosen, flush=True)


if __name__ == "__main__":
    main()

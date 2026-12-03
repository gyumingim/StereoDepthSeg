#!/usr/bin/env python3
"""realism_20261129 c05pc (2026-12-03, EXPLORATORY after the c05p honesty fail; GATE runs/realism_20261129/c05pc/GATE.md):
method C depth for every keyframe = PromptDA-L (DepthAnything/PromptDA git 9161547, weights depth-anything/prompt-depth-anything-vitl,
Apache-2.0) with prompt = a conditioned MapAnything depth dir (CC-BY-NC 4.0, research use only).  Model call copied verbatim from
r_c05p_honesty.py Models.run "C": prompt NaN nearest-filled (cv2 distance-transform labels), INTER_AREA to 518x294; RGB INTER_AREA to
952x532 (/255); PromptDA.predict; output bilinear back to 960x540.  Raw PromptDA metric depth is saved (no fit: r_fuse_moge_b.py fits
every fill per view).  A keyframe whose prompt has no finite value (leak-free run: held-out frames) gets an all-NaN Z (= no fill),
same as its prompt.  Output OUT/<kf>.npz {Z float32 HxW} like inputs/depth_mapany_cond, plus OUT/meta.json.
  ~/scanner/dc_venv/bin/python -I r_c05pc_promptda.py run PROMPT_DIR OUT
  ~/scanner/dc_venv/bin/python -I r_c05pc_promptda.py sanity OUT_JSON DIR [DIR ...]   (CPU: C vs FFS on FFS-valid px, 3 frames + all-frame NaN/inf scan)
"""
import json, sys, time
from pathlib import Path

import cv2
import numpy as np

HERE = Path(__file__).resolve().parent
S = HERE.parent; V2 = S / "runs/gsmap_20261125_121801_v2"; R = S / "runs/realism_20261129"
FUSED = V2 / "ffsonly_ba3/fused"; DUMP = V2 / "ba_partners2/run/dump_ba"
PDA_SRC = Path.home() / "scanner/dc_src/PromptDA"; PDA_CKPT = Path.home() / "scanner/models_dc/promptda_vitl/model.ckpt"
sys.path.insert(0, str(S / "gsplat")); sys.path.insert(0, str(PDA_SRC))


def nnfill(D):  # verbatim r_c05p_honesty.nnfill
    ok = np.isfinite(D) & (D > 0)
    if ok.all():
        return D.astype(np.float32)
    _, lab = cv2.distanceTransformWithLabels((~ok).astype(np.uint8), cv2.DIST_L2, 5, labelType=cv2.DIST_LABEL_PIXEL)
    lut = np.zeros(lab.max() + 1, np.float32); lut[lab[ok]] = D[ok]; return lut[lab]


def run(prompt_dir, out):
    import torch, gpu_guard, warnings
    warnings.filterwarnings("ignore")
    from promptda.promptda import PromptDA
    out.mkdir(parents=True, exist_ok=False); t0 = time.time()
    c = np.load(DUMP / "cams.npz"); kf = c["kf"].astype(int); W, H = [int(v) for v in c["size"]]
    ts = []; n_nan = 0; n_bad = 0
    with gpu_guard.job("realism c05pc promptda", out_dir=str(out.parent), torch_cap=True):
        m = PromptDA(encoder="vitl", ckpt_path=str(PDA_CKPT)).to("cuda").eval(); tl = time.time() - t0
        for n, i in enumerate(kf):
            i = int(i); P = np.load(prompt_dir / f"{i:05d}.npz")["Z"]
            if not np.isfinite(P).any():
                np.savez_compressed(out / f"{i:05d}.npz", Z=np.full((H, W), np.nan, np.float32)); n_nan += 1; continue
            rgb = cv2.cvtColor(cv2.imread(str(DUMP / "img" / f"{i:05d}.png")), cv2.COLOR_BGR2RGB); assert rgb.shape[:2] == (H, W)
            torch.cuda.synchronize(); t1 = time.time()
            with torch.no_grad():
                im = cv2.resize(rgb, (952, 532), interpolation=cv2.INTER_AREA).astype(np.float32) / 255
                pr = cv2.resize(nnfill(P), (518, 294), interpolation=cv2.INTER_AREA)
                x = torch.from_numpy(im).permute(2, 0, 1)[None].to("cuda"); p = torch.from_numpy(pr)[None, None].to("cuda")
                d = m.predict(x, p)[0, 0].float().cpu().numpy()
                D = cv2.resize(d, (W, H), interpolation=cv2.INTER_LINEAR)
            torch.cuda.synchronize(); ts.append(time.time() - t1)
            n_bad += int(not np.isfinite(D).all())
            np.savez_compressed(out / f"{i:05d}.npz", Z=D.astype(np.float32))
            if n % 50 == 0:
                print(f"{n}/{len(kf)} kf {i} {time.time() - t0:.0f}s", flush=True)
        vram = round(torch.cuda.max_memory_allocated() / 2**30, 2)
    meta = dict(made=time.strftime("%F %T"), script=__file__, rules=__doc__, prompt_dir=str(prompt_dir), dump=str(DUMP),
                model="PromptDA-L git 9161547 (Apache-2.0)", ckpt=str(PDA_CKPT), prompt_license="MapAnything CC-BY-NC-4.0 (research use only)",
                n_kf=len(kf), n_run=len(ts), n_all_nan_prompt=n_nan, n_nonfinite_output=n_bad, load_s=round(tl, 1),
                per_frame_s_median=round(float(np.median(ts)), 3) if ts else None, gpu_max_alloc_gb=vram, runtime_s=round(time.time() - t0, 1),
                torch=torch.__version__)
    (out / "meta.json").write_text(json.dumps(meta, indent=1)); print("DONE", json.dumps({k: v for k, v in meta.items() if k != "rules"}), flush=True)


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


def sanity(outj, dirs):
    c = np.load(DUMP / "cams.npz"); kf = [int(i) for i in c["kf"]]
    res = dict(made=time.strftime("%F %T"), fused=str(FUSED), dirs={})
    for d in dirs:
        d = Path(d); pm = json.loads((d / "meta.json").read_text()); pdir = Path(pm["prompt_dir"])
        # 3 frames with C depth: first / middle / last keyframe that has a finite prompt
        have = [i for i in kf if np.isfinite(np.load(pdir / f"{i:05d}.npz")["Z"]).any()]
        pick = [have[0], have[len(have) // 2], have[-1]]; rows = []
        for i in pick:
            f = np.load(FUSED / f"{i:05d}.npz"); Z = f["Z"].astype(np.float64); mt = (f["F"] == 1) & np.isfinite(Z) & (Z > 0.05)
            C = np.load(d / f"{i:05d}.npz")["Z"].astype(np.float64); P = np.load(pdir / f"{i:05d}.npz")["Z"].astype(np.float64)
            e = np.abs(C[mt] - Z[mt]) / Z[mt]; a, b, _, m1 = robust_fit(C[mt], Z[mt])
            pv = mt & np.isfinite(P); ep = np.abs(P[pv] - Z[pv]) / Z[pv]
            rows.append(dict(kf=i, n_ffs_px=int(mt.sum()), C_nonfinite=int((~np.isfinite(C)).sum()), C_min=float(np.nanmin(C)), C_max=float(np.nanmax(C)),
                             C_vs_ffs_med_rel=float(np.median(e)), C_vs_ffs_p90_rel=float(np.percentile(e, 90)),
                             C_fit_a=a, C_fit_b=b, C_fit_med_rel=m1, prompt_vs_ffs_med_rel=float(np.median(ep)), prompt_valid_share=float(np.isfinite(P).mean())))
        nonfin = 0; nanframes = 0
        for i in kf:
            C = np.load(d / f"{i:05d}.npz")["Z"]
            if not np.isfinite(C).any():
                nanframes += 1
            else:
                nonfin += int((~np.isfinite(C)).sum())
        res["dirs"][str(d)] = dict(frames=rows, n_all_nan_frames=nanframes, n_nonfinite_px_in_other_frames=nonfin)
        print(d.name, json.dumps(res["dirs"][str(d)]), flush=True)
    Path(outj).write_text(json.dumps(res, indent=1))


if __name__ == "__main__":
    if sys.argv[1] == "run":
        run(Path(sys.argv[2]), Path(sys.argv[3]))
    else:
        sanity(sys.argv[2], sys.argv[3:])

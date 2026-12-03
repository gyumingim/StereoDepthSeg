"""SAM 3.1 mask preview (12-03), IMAGE mode (per frame, no tracking). Local checkpoint only (HF_HUB_OFFLINE=1, load_from_HF=False).
Inputs : 20 keyframes evenly spread over dump_ba/cams.npz kf (same DUMP/img/<kf>.png 960x540 undistorted keyframes as r_depth_moge3 / r_fuse_moge_b),
         FFS = ffsonly_ba3/fused/<kf>.npz (Z, F, S), valid FFS = F == 1 (as r_fuse_moge_b with FUSE_FFS_DIR=ffsonly_ba3/fused).
Outputs: OUT/<kf>.npz  masks (N,H,W packbits), prompt, cls, score, box, inst (per-frame instance id), label map (H,W uint8; 0 = none, c+1 = class c, highest score wins)
         OUT/<kf>_overlay.jpg (class colour fill + instance outline + legend), OUT/<kf>_label.png, OUT/stats.json (per frame classes, FFS coverage of wall/floor/ceiling)
  HF_HUB_OFFLINE=1 nice -n 10 ~/scanner/sam3_venv/bin/python r_sam31_preview.py [--n 20] [--thr 0.5]"""
import os, sys, time, json, argparse
os.environ.setdefault("HF_HUB_OFFLINE", "1"); os.environ.setdefault("TRANSFORMERS_OFFLINE", "1")
import numpy as np, cv2, torch
from PIL import Image
from pathlib import Path
H0 = Path.home() / "scanner"
CKPT = H0 / "models_dc/sam3.1/sam3.1_multiplex.pt"
V2 = H0 / "StereoDepthSeg-gsmap/scan3d/runs/gsmap_20261125_121801_v2"
DUMP = V2 / "ba_partners2/run/dump_ba"; FUSED = V2 / "ffsonly_ba3/fused"
OUT = H0 / "StereoDepthSeg-gsmap/scan3d/runs/realism_20261129/sam31_preview"
PROMPTS = ["wall", "floor", "ceiling", "desk", "table", "box", "shelf", "cabinet", "door", "chair", "person", "monitor"]
COLORS = {  # BGR, distinct
    "wall": (180, 119, 31), "floor": (14, 127, 255), "ceiling": (232, 199, 174), "desk": (44, 160, 44), "table": (138, 223, 152), "box": (40, 39, 214),
    "shelf": (189, 103, 148), "cabinet": (75, 86, 140), "door": (194, 119, 227), "chair": (34, 189, 188), "person": (0, 255, 255), "monitor": (207, 190, 23)}

def pick_kfs(n):
    kf = np.load(DUMP / "cams.npz")["kf"].astype(int)
    kf = np.array([i for i in kf if (FUSED / f"{i:05d}.npz").exists() and (DUMP / "img" / f"{i:05d}.png").exists()])
    idx = np.round(np.linspace(0, len(kf) - 1, n)).astype(int)
    return [int(kf[j]) for j in idx], len(kf)

def overlay(bgr, recs):
    ov = bgr.copy(); H, W = bgr.shape[:2]
    for r in sorted(recs, key=lambda r: -r["m"].sum()):  # big first, small on top
        ov[r["m"]] = (0.45 * np.array(COLORS[r["prompt"]]) + 0.55 * ov[r["m"]]).astype(np.uint8)
    for r in recs:
        cs, _ = cv2.findContours(r["m"].astype(np.uint8), cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
        cv2.drawContours(ov, cs, -1, (255, 255, 255), 3); cv2.drawContours(ov, cs, -1, COLORS[r["prompt"]], 1)
        ys, xs = np.nonzero(r["m"])
        if len(xs):
            x, y = int(np.median(xs)), int(np.median(ys)); t = f"{r['prompt']}#{r['inst']} {r['score']:.2f}"
            cv2.putText(ov, t, (x - 30, y), cv2.FONT_HERSHEY_SIMPLEX, 0.42, (0, 0, 0), 3, cv2.LINE_AA)
            cv2.putText(ov, t, (x - 30, y), cv2.FONT_HERSHEY_SIMPLEX, 0.42, (255, 255, 255), 1, cv2.LINE_AA)
    leg = np.full((26, W, 3), 32, np.uint8); x = 6; found = {r["prompt"] for r in recs}
    for p in PROMPTS:
        c = COLORS[p] if p in found else (90, 90, 90)
        cv2.rectangle(leg, (x, 7), (x + 12, 19), c, -1)
        cv2.putText(leg, p, (x + 15, 18), cv2.FONT_HERSHEY_SIMPLEX, 0.42, (255, 255, 255) if p in found else (130, 130, 130), 1, cv2.LINE_AA)
        x += 22 + 8 * len(p)
    return np.vstack([ov, leg])

def main():
    ap = argparse.ArgumentParser(); ap.add_argument("--n", type=int, default=20); ap.add_argument("--thr", type=float, default=0.5); a = ap.parse_args()
    OUT.mkdir(parents=True, exist_ok=False if not (OUT / "stats.json").exists() else True)
    if (OUT / "stats.json").exists(): sys.exit(f"{OUT}/stats.json exists, refusing to overwrite")
    kfs, nkf = pick_kfs(a.n); print("kfs", kfs, "of", nkf, flush=True)
    from sam3.model_builder import build_sam3_image_model
    from sam3.model.sam3_image_processor import Sam3Processor
    t0 = time.time(); model = build_sam3_image_model(checkpoint_path=str(CKPT), load_from_HF=False); t_load = time.time() - t0
    proc = Sam3Processor(model, confidence_threshold=a.thr)
    torch.cuda.reset_peak_memory_stats(); frames = []; tt = time.time()
    for k, i in enumerate(kfs):
        bgr = cv2.imread(str(DUMP / "img" / f"{i:05d}.png")); im = Image.fromarray(cv2.cvtColor(bgr, cv2.COLOR_BGR2RGB)); H, W = bgr.shape[:2]
        t1 = time.time(); recs = []
        with torch.autocast("cuda", dtype=torch.bfloat16):
            st = proc.set_image(im)
            for c, p in enumerate(PROMPTS):
                o = proc.set_text_prompt(state=st, prompt=p)
                ms = o["masks"][:, 0].cpu().numpy(); sc = o["scores"].float().cpu().numpy(); bx = o["boxes"].float().cpu().numpy()
                for j in range(len(sc)):
                    if ms[j].sum() == 0: continue
                    recs.append(dict(prompt=p, cls=c, score=float(sc[j]), box=bx[j].tolist(), m=ms[j].astype(bool)))
        torch.cuda.synchronize(); dt = time.time() - t1
        for n, r in enumerate(recs): r["inst"] = n
        lab = np.zeros((H, W), np.uint8); best = np.zeros((H, W), np.float32)
        for r in recs:
            u = r["m"] & (r["score"] > best); lab[u] = r["cls"] + 1; best[u] = r["score"]
        f = np.load(FUSED / f"{i:05d}.npz"); F = f["F"]; Z = f["Z"]; ffs = (F == 1) & np.isfinite(Z) & (Z > 0)
        cov = {}
        for p in ["wall", "floor", "ceiling"]:
            ins = [r for r in recs if r["prompt"] == p]
            if not ins: continue
            u = np.zeros((H, W), bool)
            for r in ins: u |= r["m"]
            cov[p] = dict(n_inst=len(ins), area_frac=round(float(u.mean()), 4), ffs_frac=round(float(ffs[u].mean()), 4), ffs_px=int(ffs[u].sum()),
                          per_inst=[dict(inst=r["inst"], area_px=int(r["m"].sum()), ffs_px=int(ffs[r["m"]].sum()), ffs_frac=round(float(ffs[r["m"]].mean()), 4)) for r in ins])
        np.savez_compressed(OUT / f"{i:05d}.npz", masks=np.packbits(np.stack([r["m"] for r in recs]) if recs else np.zeros((0, H, W), bool), axis=-1),
                            shape=np.array([len(recs), H, W]), prompt=np.array([r["prompt"] for r in recs]), cls=np.array([r["cls"] for r in recs], np.int16),
                            score=np.array([r["score"] for r in recs], np.float32), box=np.array([r["box"] for r in recs], np.float32).reshape(-1, 4),
                            inst=np.array([r["inst"] for r in recs], np.int16), label=lab, prompts=np.array(PROMPTS))
        cv2.imwrite(str(OUT / f"{i:05d}_label.png"), lab)
        cv2.imwrite(str(OUT / f"{i:05d}_overlay.jpg"), overlay(bgr, recs), [cv2.IMWRITE_JPEG_QUALITY, 90])
        cnt = {}
        for r in recs: cnt[r["prompt"]] = cnt.get(r["prompt"], 0) + 1
        frames.append(dict(kf=i, order=k, sec=round(dt, 3), counts=cnt, scores={p: [round(r["score"], 3) for r in recs if r["prompt"] == p] for p in cnt},
                           ffs_frame_frac=round(float(ffs.mean()), 4), cov=cov))
        print(f"{k + 1}/{len(kfs)} kf {i} {dt:.2f}s {cnt} cov {{{', '.join(f'{p}:{v['ffs_frac']:.1%}' for p, v in cov.items())}}} gpu {torch.cuda.max_memory_allocated() / 2**30:.2f} GB", flush=True)
    res = dict(script=__file__, made=time.strftime("%F %T"), mode="image (per frame, no tracking)", ckpt=str(CKPT), thr=a.thr, prompts=PROMPTS, n_kf_total=nkf,
               kfs=kfs, img_dir=str(DUMP / "img"), ffs_dir=str(FUSED), ffs_valid="F == 1 & finite Z > 0", load_s=round(t_load, 1),
               total_s=round(time.time() - tt, 1), sec_per_frame_12prompts=round(float(np.mean([f["sec"] for f in frames[1:]])), 3),
               peak_alloc_GB=round(torch.cuda.max_memory_allocated() / 2**30, 2), peak_reserved_GB=round(torch.cuda.max_memory_reserved() / 2**30, 2),
               torch=torch.__version__, autocast="bf16", frames=frames)
    json.dump(res, open(OUT / "stats.json", "w"), indent=1); print("DONE", res["sec_per_frame_12prompts"], res["peak_alloc_GB"])

if __name__ == "__main__":
    main()

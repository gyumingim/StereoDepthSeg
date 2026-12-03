"""c05pl step 2 (2026-12-03, GATE runs/realism_20261129/c05pl/GATE.md): SAM 3.1 IMAGE mode on ALL dump_ba keyframes (cams.npz kf = the list
r_fuse_moge_b.py iterates), planar prompts floor / wall / ceiling / door, keep score >= 0.5. Same loading / inference as r_sam31_preview.py.
Out: runs/realism_20261129/c05pl/sam_masks/<kf>.npz  masks (N,H,W packbits on last axis), shape, prompt, score, box; stats.json. Resumable.
  HF_HUB_OFFLINE=1 nice -n 10 ~/scanner/sam3_venv/bin/python r_c05pl_sam.py"""
import os, sys, time, json
os.environ.setdefault("HF_HUB_OFFLINE", "1"); os.environ.setdefault("TRANSFORMERS_OFFLINE", "1")
import numpy as np, cv2, torch
from PIL import Image
from pathlib import Path
H0 = Path.home() / "scanner"
CKPT = H0 / "models_dc/sam3.1/sam3.1_multiplex.pt"
V2 = H0 / "StereoDepthSeg-gsmap/scan3d/runs/gsmap_20261125_121801_v2"
DUMP = V2 / "ba_partners2/run/dump_ba"
OUT = H0 / "StereoDepthSeg-gsmap/scan3d/runs/realism_20261129/c05pl/sam_masks"
PROMPTS = ["floor", "wall", "ceiling", "door"]; THR = 0.5
# 12-03 P2 fix: SAM_PROMPTS="a,b,..." SAM_THR=0.4 SAM_OUT=<dir> (furniture masks); unset = planar run as before
if os.environ.get("SAM_PROMPTS"):
    PROMPTS = os.environ["SAM_PROMPTS"].split(","); THR = float(os.environ.get("SAM_THR", "0.4")); OUT = Path(os.environ["SAM_OUT"])


def main():
    OUT.mkdir(parents=True, exist_ok=True)
    kf = [int(i) for i in np.load(DUMP / "cams.npz")["kf"]]
    from sam3.model_builder import build_sam3_image_model
    from sam3.model.sam3_image_processor import Sam3Processor
    t0 = time.time(); model = build_sam3_image_model(checkpoint_path=str(CKPT), load_from_HF=False); t_load = time.time() - t0
    proc = Sam3Processor(model, confidence_threshold=THR); torch.cuda.reset_peak_memory_stats()
    secs = []; cnt_all = {p: 0 for p in PROMPTS}; tt = time.time()
    for k, i in enumerate(kf):
        f = OUT / f"{i:05d}.npz"
        if f.exists():
            continue
        bgr = cv2.imread(str(DUMP / "img" / f"{i:05d}.png")); im = Image.fromarray(cv2.cvtColor(bgr, cv2.COLOR_BGR2RGB)); H, W = bgr.shape[:2]
        t1 = time.time(); recs = []
        with torch.autocast("cuda", dtype=torch.bfloat16):
            st = proc.set_image(im)
            for p in PROMPTS:
                o = proc.set_text_prompt(state=st, prompt=p)
                ms = o["masks"][:, 0].cpu().numpy(); sc = o["scores"].float().cpu().numpy(); bx = o["boxes"].float().cpu().numpy()
                for j in range(len(sc)):
                    if ms[j].sum() == 0 or sc[j] < THR:
                        continue
                    recs.append(dict(prompt=p, score=float(sc[j]), box=bx[j].tolist(), m=ms[j].astype(bool)))
        torch.cuda.synchronize(); secs.append(time.time() - t1)
        for r in recs:
            cnt_all[r["prompt"]] += 1
        np.savez_compressed(f, masks=np.packbits(np.stack([r["m"] for r in recs]) if recs else np.zeros((0, H, W), bool), axis=-1),
                            shape=np.array([len(recs), H, W]), prompt=np.array([r["prompt"] for r in recs] or [""])[:len(recs)],
                            score=np.array([r["score"] for r in recs], np.float32), box=np.array([r["box"] for r in recs], np.float32).reshape(-1, 4))
        if k % 25 == 0:
            print(f"{k + 1}/{len(kf)} kf {i} {secs[-1]:.2f}s n {len(recs)} {time.time() - tt:.0f}s gpu {torch.cuda.max_memory_allocated() / 2**30:.2f} GB", flush=True)
    res = dict(script=__file__, made=time.strftime("%F %T"), mode="image (per frame, no tracking)", ckpt=str(CKPT), thr=THR, prompts=PROMPTS,
               n_kf=len(kf), img_dir=str(DUMP / "img"), load_s=round(t_load, 1), total_s=round(time.time() - tt, 1),
               sec_per_frame=round(float(np.median(secs)), 3) if secs else None, n_inst_this_run=cnt_all,
               peak_alloc_GB=round(torch.cuda.max_memory_allocated() / 2**30, 2), torch=torch.__version__, autocast="bf16")
    json.dump(res, open(OUT / "stats.json", "w"), indent=1); print("DONE", json.dumps(res))


if __name__ == "__main__":
    main()

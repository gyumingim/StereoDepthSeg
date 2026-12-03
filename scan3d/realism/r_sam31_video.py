"""SAM 3.1 VIDEO/tracker test (12-03): multiplex video predictor on N contiguous keyframes of 121801 (dump_ba/img), text prompt per pass
(reset_session between prompts, as the official sam3.1 notebook). Checks whether the same object keeps its id across frames.
Local checkpoint only, use_fa3=False (flash-attn-3 not installed), compile=False.
Outputs: OUT/video_run/frames/<j>.jpg (input copies), OUT/video_run/<prompt>.npz (per frame obj ids, probs, packed masks), OUT/video_run/strip_<prompt>.jpg,
         OUT/video_run/video_stats.json
  HF_HUB_OFFLINE=1 nice -n 10 ~/scanner/sam3_venv/bin/python r_sam31_video.py [--start-kf 2583] [--n 20]"""
import os, sys, time, json, argparse
os.environ.setdefault("HF_HUB_OFFLINE", "1"); os.environ.setdefault("TRANSFORMERS_OFFLINE", "1")
import numpy as np, cv2, torch
from pathlib import Path
H0 = Path.home() / "scanner"
CKPT = H0 / "models_dc/sam3.1/sam3.1_multiplex.pt"
DUMP = H0 / "StereoDepthSeg-gsmap/scan3d/runs/gsmap_20261125_121801_v2/ba_partners2/run/dump_ba"
OUT = H0 / "StereoDepthSeg-gsmap/scan3d/runs/realism_20261129/sam31_preview/video_run"
PROMPTS = ["box", "chair", "desk", "monitor", "wall", "floor"]

def main():
    ap = argparse.ArgumentParser(); ap.add_argument("--start-kf", type=int, default=2583); ap.add_argument("--n", type=int, default=20); a = ap.parse_args()
    if (OUT / "video_stats.json").exists(): sys.exit(f"{OUT}/video_stats.json exists, refusing to overwrite")
    (OUT / "frames").mkdir(parents=True, exist_ok=True)
    kf = np.load(DUMP / "cams.npz")["kf"].astype(int); s = int(np.searchsorted(kf, a.start_kf)); kfs = [int(x) for x in kf[s:s + a.n]]
    for j, i in enumerate(kfs):
        cv2.imwrite(str(OUT / "frames" / f"{j:05d}.jpg"), cv2.imread(str(DUMP / "img" / f"{i:05d}.png")), [cv2.IMWRITE_JPEG_QUALITY, 95])
    print("kfs", kfs, flush=True)
    from sam3.model_builder import build_sam3_multiplex_video_predictor
    t0 = time.time()
    pred = build_sam3_multiplex_video_predictor(checkpoint_path=str(CKPT), use_fa3=False, compile=False, max_num_objects=64, async_loading_frames=False)
    t_load = time.time() - t0; torch.cuda.reset_peak_memory_stats()
    # upstream bug at sam3 31cb7e6: Sam3BasePredictor.start_session passes offload_state_to_cpu, multiplex init_state does not accept it -> drop it
    _init = pred.model.init_state
    pred.model.init_state = lambda offload_state_to_cpu=False, **kw: _init(**kw)
    sid = pred.handle_request(dict(type="start_session", resource_path=str(OUT / "frames")))["session_id"]
    res = dict(script=__file__, made=time.strftime("%F %T"), mode="video (multiplex tracker, text prompt on frame 0, propagate forward)", kfs=kfs,
               ckpt=str(CKPT), load_s=round(t_load, 1), prompts={})
    for p in PROMPTS:
        pred.handle_request(dict(type="reset_session", session_id=sid))
        t1 = time.time()
        r0 = pred.handle_request(dict(type="add_prompt", session_id=sid, frame_index=0, text=p))
        outs = {}
        for r in pred.handle_stream_request(dict(type="propagate_in_video", session_id=sid)):
            outs[r["frame_index"]] = r["outputs"]
        torch.cuda.synchronize(); dt = time.time() - t1
        if p == PROMPTS[0]: print("output keys", {k: (type(v).__name__, getattr(v, "shape", None)) for k, v in outs[0].items()}, flush=True)
        ids_per = []; masks = []; probs = []
        for j in range(len(kfs)):
            o = outs.get(j, {}); ids = np.asarray(o.get("out_obj_ids", []), int).tolist(); ids_per.append(ids)
            m = np.asarray(o.get("out_binary_masks", np.zeros((0, 540, 960), bool))).astype(bool); masks.append(m)
            probs.append(np.asarray(o.get("out_probs", np.zeros(len(ids))), np.float32).tolist())
        allids = sorted({i for ids in ids_per for i in ids})
        life = {int(i): sum(i in ids for ids in ids_per) for i in allids}
        res["prompts"][p] = dict(sec=round(dt, 2), sec_per_frame=round(dt / len(kfs), 3), n_ids_total=len(allids), ids_per_frame=ids_per,
                                 frames_seen_per_id=life, n_ids_seen_all_frames=int(sum(v == len(kfs) for v in life.values())))
        np.savez_compressed(OUT / f"{p}.npz", kfs=np.array(kfs), ids=np.array(json.dumps(ids_per)), probs=np.array(json.dumps(probs)),
                            masks=np.packbits(np.concatenate([m for m in masks if len(m)] or [np.zeros((0, 540, 960), bool)]), axis=-1),
                            n_per_frame=np.array([len(m) for m in masks]))
        # strip: every 4th frame, colour by obj id
        rng = np.random.default_rng(0); col = {i: tuple(int(c) for c in rng.integers(40, 255, 3)) for i in allids}
        tiles = []
        for j in range(0, len(kfs), 4):
            im = cv2.imread(str(OUT / "frames" / f"{j:05d}.jpg")); ov = im.copy()
            for oid, m in zip(ids_per[j], masks[j]):
                ov[m] = (0.5 * np.array(col[oid]) + 0.5 * ov[m]).astype(np.uint8)
                ys, xs = np.nonzero(m)
                if len(xs): cv2.putText(ov, str(oid), (int(np.median(xs)), int(np.median(ys))), cv2.FONT_HERSHEY_SIMPLEX, 0.9, (255, 255, 255), 2, cv2.LINE_AA)
            cv2.putText(ov, f"{p} f{j} kf{kfs[j]}", (8, 28), cv2.FONT_HERSHEY_SIMPLEX, 0.9, (0, 255, 255), 2, cv2.LINE_AA)
            tiles.append(cv2.resize(ov, (480, 270)))
        cv2.imwrite(str(OUT / f"strip_{p}.jpg"), np.hstack(tiles), [cv2.IMWRITE_JPEG_QUALITY, 85])
        print(p, f"{dt:.1f}s", "ids", len(allids), "life", life, f"gpu {torch.cuda.max_memory_allocated() / 2**30:.2f} GB", flush=True)
    res["peak_alloc_GB"] = round(torch.cuda.max_memory_allocated() / 2**30, 2); res["peak_reserved_GB"] = round(torch.cuda.max_memory_reserved() / 2**30, 2)
    pred.handle_request(dict(type="close_session", session_id=sid))
    json.dump(res, open(OUT / "video_stats.json", "w"), indent=1); print("DONE")

if __name__ == "__main__":
    main()

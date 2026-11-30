#!/usr/bin/env python3
"""realism_20261129 c18 - 0-minute person test on the 494 training keyframes (gate: runs/realism_20261129/c18/GATE.md).
Detector: torchvision fasterrcnn_mobilenet_v3_large_fpn, weights FasterRCNN_MobileNet_V3_Large_FPN_Weights.COCO_V1 (download.pytorch.org,
user-approved; torchvision code BSD-3, weight licence assumed to follow torchvision BSD-3, COCO annotations CC-BY 4.0 - assumption).
No Ultralytics / AGPL. Images: the 494 keyframes dump_ba/img/<frame>.png (cams() kf list; 960x540 undistorted = the training views).
Hit = COCO label 1 (person), score >= 0.5, box area >= 0.5 % of the image. Person boxes with score >= 0.3 are all recorded (hit flag).
Rule: < 1 % of keyframes with a hit -> drop person masking (log only); >= 1 % -> a masking cycle goes into the backlog.
Output: OUT/persons.json (per-frame boxes) + OUT/hits_sheet.jpg (contact sheet of hit frames, boxes drawn) + OUT/near_sheet.jpg (the 12
highest person scores that are NOT hits, for an eye check).
  python r_c18_person.py OUTDIR [--test N]     (--test N: first N frames, random-init weights, CPU, no download - code check only)
"""
import json, sys, time
from pathlib import Path

import cv2
import numpy as np

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE.parent / "appear"))
SCORE, AREA, RULE = 0.5, 0.005, 0.01


def sheet(items, path, ncol=4, w=320):
    if not items:
        return False
    th = []
    for f, im, boxes in items:
        im = im.copy()
        for b in boxes:
            x0, y0, x1, y1 = [int(round(v)) for v in b["box"]]
            cv2.rectangle(im, (x0, y0), (x1, y1), (0, 0, 255) if b["hit"] else (0, 200, 255), 3)
            cv2.putText(im, f"{b['score']:.2f}", (x0 + 4, max(y0 + 28, 28)), cv2.FONT_HERSHEY_SIMPLEX, 0.9, (0, 0, 255), 2)
        t = cv2.resize(im, (w, int(im.shape[0] * w / im.shape[1])), interpolation=cv2.INTER_AREA)
        cv2.putText(t, str(f), (6, t.shape[0] - 8), cv2.FONT_HERSHEY_SIMPLEX, 0.6, (255, 255, 0), 2); th.append(t)
    while len(th) % ncol:
        th.append(np.zeros_like(th[0]))
    cv2.imwrite(str(path), np.concatenate([np.concatenate(th[i:i + ncol], 1) for i in range(0, len(th), ncol)], 0), [cv2.IMWRITE_JPEG_QUALITY, 88])
    return True


def main():
    import torch
    import torchvision
    from torchvision.models.detection import FasterRCNN_MobileNet_V3_Large_FPN_Weights, fasterrcnn_mobilenet_v3_large_fpn
    from common import DUMP, cams
    args = sys.argv[1:]; out = Path(args.pop(0)); test = int(args[args.index("--test") + 1]) if "--test" in args else 0
    out.mkdir(parents=True, exist_ok=True); t0 = time.time()
    kf, _, _, (W, H), _ = cams(); frames = [int(f) for f in kf]
    if test:
        frames = frames[:test]; dev = "cpu"; wts = None
        model = fasterrcnn_mobilenet_v3_large_fpn(weights=None, weights_backbone=None, num_classes=91)
    else:
        dev = "cuda" if torch.cuda.is_available() else "cpu"; wts = FasterRCNN_MobileNet_V3_Large_FPN_Weights.COCO_V1
        model = fasterrcnn_mobilenet_v3_large_fpn(weights=wts, weights_backbone=None)
    model = model.to(dev).eval(); per, hits, near = [], [], []
    with torch.no_grad():
        for k, f in enumerate(frames):
            p = DUMP / "img" / f"{f:05d}.png"; bgr = cv2.imread(str(p)); h, w = bgr.shape[:2]
            x = torch.from_numpy(cv2.cvtColor(bgr, cv2.COLOR_BGR2RGB)).float().div(255).permute(2, 0, 1).to(dev)
            r = model([x])[0]; boxes = []
            for b, lab, s in zip(r["boxes"].cpu().numpy(), r["labels"].cpu().numpy(), r["scores"].cpu().numpy()):
                if int(lab) != 1 or float(s) < 0.3:
                    continue
                ar = float((b[2] - b[0]) * (b[3] - b[1]) / (w * h))
                boxes.append(dict(box=[float(v) for v in b], score=float(s), area_share=ar, hit=bool(s >= SCORE and ar >= AREA)))
            hit = any(b["hit"] for b in boxes); per.append(dict(frame=f, hit=hit, boxes=boxes))
            if hit:
                hits.append((f, bgr, boxes))
            elif boxes:
                near.append((max(b["score"] for b in boxes), f, bgr, boxes)); near = sorted(near, key=lambda z: -z[0])[:12]
            if k % 50 == 0:
                print("c18", k, len(frames), "hits", len(hits), flush=True)
    n_hit = sum(p_["hit"] for p_ in per); share = n_hit / max(len(per), 1)
    o = dict(made=time.strftime("%F %T"), script=__file__, rules=__doc__, gate="runs/realism_20261129/c18/GATE.md",
             inputs=dict(images=str(DUMP / "img"), frames_from="dump_ba/cams.npz kf", n_frames=len(per)),
             detector=dict(model="fasterrcnn_mobilenet_v3_large_fpn", weights=str(wts) if wts else "random init (--test)",
                           url=wts.url if wts else None, torchvision=torchvision.__version__, torch=torch.__version__, device=dev),
             thresholds=dict(score=SCORE, area_share=AREA, record_score=0.3, rule_share=RULE), test=test,
             n_hit_frames=int(n_hit), hit_share=share,
             decision=("person share >= 1 %: masking cycle -> backlog" if share >= RULE else "person share < 1 %: drop person masking (log only)"),
             hit_frames=[p_["frame"] for p_ in per if p_["hit"]], per_frame=per, runtime_s=round(time.time() - t0, 1))
    o["hits_sheet"] = "hits_sheet.jpg" if sheet(hits[:48], out / "hits_sheet.jpg") else None
    o["near_sheet"] = "near_sheet.jpg" if sheet([(f, im, b) for _, f, im, b in near], out / "near_sheet.jpg") else None
    if len(hits) > 48:
        o["hits_sheet_note"] = f"sheet shows the first 48 of {len(hits)} hit frames"
    (out / "persons.json").write_text(json.dumps(o, indent=1))
    print(json.dumps({k: o[k] for k in ("n_hit_frames", "hit_share", "decision", "hit_frames")}))


if __name__ == "__main__":
    main()

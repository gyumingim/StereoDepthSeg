#!/usr/bin/env python3
"""realism_20261129 c19 - person ignore masks for gsm_train --img-masks (gate: runs/realism_20261129/c19/GATE.md). CPU only.
Input: c18/persons.json (torchvision fasterrcnn_mobilenet_v3_large_fpn on the 494 training keyframes dump_ba/img, 960x540 = the training
images, used unresized by gsm_train). Every person box with score >= 0.5 and box area >= 0.5 % of the image (= the c18 "hit" rule, incl.
the false positives) is filled, dilated by 10 % of the box width (left / right) and 10 % of the box height (top / bottom), clipped.
Output: OUT/masks/<frame:05d>.png for ALL 494 keyframes (uint8, 255 = ignore, 0 = keep; the size of the dump images),
OUT/masks_sheet.jpg (8 masked keyframes spread over the masked list, mask tinted red), OUT/masks.json (made, inputs, counts, shares).
  python r_c19_masks.py OUTDIR [persons.json]
"""
import json, sys, time
from pathlib import Path

import cv2
import numpy as np

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE.parent / "appear"))
R = HERE.parent / "runs/realism_20261129"
SCORE, AREA, DIL = (float(__import__("os").environ.get(k, d)) for k, d in (("MASK_SCORE", 0.5), ("MASK_AREA", 0.005), ("MASK_DIL", 0.10)))  # c19b: env override


def main():
    from common import DUMP, cams
    out = Path(sys.argv[1]); pj = Path(sys.argv[2]) if len(sys.argv) > 2 else R / "c18/persons.json"
    md = out / "masks"; md.mkdir(parents=True, exist_ok=True); t0 = time.time()
    P = json.loads(pj.read_text()); per = {int(p["frame"]): p for p in P["per_frame"]}
    kf, _, _, (W, H), _ = cams(); frames = [int(f) for f in kf]
    assert set(per) == set(frames), "persons.json frames != dump keyframes"
    im0 = cv2.imread(str(DUMP / "img" / f"{frames[0]:05d}.png")); assert im0.shape[:2] == (H, W), "dump image size != cams size"
    shares, masked, nbox = {}, [], 0
    for f in frames:
        m = np.zeros((H, W), np.uint8)
        for b in per[f]["boxes"]:
            x0, y0, x1, y1 = b["box"]; ar = (x1 - x0) * (y1 - y0) / (W * H)
            if b["score"] < SCORE or ar < AREA:
                continue
            dx, dy = DIL * (x1 - x0), DIL * (y1 - y0); nbox += 1
            xa, ya = max(0, int(np.floor(x0 - dx))), max(0, int(np.floor(y0 - dy)))
            xb, yb = min(W, int(np.ceil(x1 + dx))), min(H, int(np.ceil(y1 + dy)))
            m[ya:yb, xa:xb] = 255
        cv2.imwrite(str(md / f"{f:05d}.png"), m)
        shares[f] = float((m > 0).mean())
        if shares[f] > 0:
            masked.append(f)
    hit_c18 = sorted(int(x) for x in P["hit_frames"])
    # sheet: 8 masked frames spread over the masked list
    pick = [masked[i] for i in np.unique(np.linspace(0, len(masked) - 1, min(8, len(masked))).round().astype(int))] if masked else []
    th = []
    for f in pick:
        im = cv2.imread(str(DUMP / "img" / f"{f:05d}.png")); m = cv2.imread(str(md / f"{f:05d}.png"), cv2.IMREAD_GRAYSCALE) > 127
        ov = im.copy(); ov[m] = (0.45 * ov[m] + 0.55 * np.array([0, 0, 255])).astype(np.uint8)
        cnt, _ = cv2.findContours(m.astype(np.uint8), cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE); cv2.drawContours(ov, cnt, -1, (0, 0, 255), 2)
        t = cv2.resize(ov, (W // 2, H // 2), interpolation=cv2.INTER_AREA)
        cv2.putText(t, f"{f}  {shares[f] * 100:.1f}%", (8, t.shape[0] - 10), cv2.FONT_HERSHEY_SIMPLEX, 0.7, (255, 255, 0), 2); th.append(t)
    if th:
        while len(th) % 4:
            th.append(np.zeros_like(th[0]))
        cv2.imwrite(str(out / "masks_sheet.jpg"), np.concatenate([np.concatenate(th[i:i + 4], 1) for i in range(0, len(th), 4)], 0),
                    [cv2.IMWRITE_JPEG_QUALITY, 88])
    sm = [shares[f] for f in masked]
    o = dict(made=time.strftime("%F %T"), script=__file__, rules=__doc__, gate="runs/realism_20261129/c19/GATE.md",
             inputs=dict(persons=str(pj), persons_made=P.get("made"), images=str(DUMP / "img"), size=[W, H]),
             thresholds=dict(score=SCORE, area_share=AREA, dilate_share_each_side=DIL),
             n_frames=len(frames), n_masked_frames=len(masked), n_boxes=nbox, c18_hit_frames=len(hit_c18),
             masked_equals_c18_hits=bool(masked == hit_c18),
             mean_masked_share_masked_frames=float(np.mean(sm)) if sm else 0.0, max_masked_share=float(np.max(sm)) if sm else 0.0,
             mean_masked_share_all_frames=float(np.mean(list(shares.values()))),
             n_masked_in_2590_3058=int(sum(2590 <= f <= 3058 for f in masked)), masked_frames=masked,
             share_per_masked_frame={str(f): round(shares[f], 4) for f in masked}, sheet_frames=pick, masks_dir=str(md),
             runtime_s=round(time.time() - t0, 1))
    (out / "masks.json").write_text(json.dumps(o, indent=1))
    print(json.dumps({k: o[k] for k in ("n_masked_frames", "n_boxes", "c18_hit_frames", "masked_equals_c18_hits", "mean_masked_share_masked_frames",
                                        "max_masked_share", "mean_masked_share_all_frames", "n_masked_in_2590_3058")}))


if __name__ == "__main__":
    main()

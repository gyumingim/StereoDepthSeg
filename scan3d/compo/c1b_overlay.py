#!/usr/bin/env python3
"""compo: label overlays (eye check) + G1 click scoring. out: seg/overlay_<kf>.jpg, seg/sheet.jpg, seg/g1.json"""
import json

import cv2
import numpy as np

from common import OUT, img, now, wjson

import sys
SEG = OUT / (sys.argv[1] if len(sys.argv) > 1 else "seg")
COL = [(0, 0, 0), (255, 64, 64), (64, 255, 64), (64, 64, 255), (255, 255, 0), (255, 0, 255), (0, 255, 255), (255, 128, 0), (128, 0, 255),
       (0, 128, 255), (128, 255, 128), (200, 200, 200)]


def main():
    s = json.loads((SEG / "seg.json").read_text()); kfs = s["kf"]; names = s["names"]
    cl = json.loads((OUT / "clicks.json").read_text())["objects"]
    ims = []
    for k in kfs:
        L = cv2.imread(str(SEG / "labels" / f"{k:05d}.png"), 0); im = img(k).astype(np.float32)
        ov = im.copy()
        for oi in range(len(names)):
            m = L == oi + 1
            ov[m] = 0.45 * im[m] + 0.55 * np.array(COL[oi + 1], np.float32)
        ov = np.ascontiguousarray(ov.astype(np.uint8))
        for oi in range(len(names)):
            m = L == oi + 1
            if m.any():
                cs, _ = cv2.findContours(m.astype(np.uint8), cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
                cv2.drawContours(ov, cs, -1, COL[oi + 1], 1)
                ys, xs = np.nonzero(m); cv2.putText(ov, names[oi], (int(xs.mean()) - 30, int(ys.mean())), 0, 0.45, (255, 255, 255), 1)
        for nm, o in cl.items():
            c = o["clicks"].get(str(k))
            if c:
                cv2.drawMarker(ov, tuple(c), (255, 255, 255), cv2.MARKER_CROSS, 12, 2)
        cv2.putText(ov, str(k), (5, 25), 0, 0.8, (0, 255, 255), 2)
        cv2.imwrite(str(SEG / f"overlay_{k}.jpg"), ov.astype(np.uint8)); ims.append(cv2.resize(ov.astype(np.uint8), (480, 270)))
    while len(ims) % 4:
        ims.append(np.zeros_like(ims[0]))
    cv2.imwrite(str(SEG / "sheet.jpg"), np.vstack([np.hstack(ims[i:i + 4]) for i in range(0, len(ims), 4)]))
    # G1
    per = {}
    for oi, nm in enumerate(names):
        o = cl[nm]; hits = []; cov = []
        for k in kfs:
            L = cv2.imread(str(SEG / "labels" / f"{k:05d}.png"), 0); cov.append(bool((L == oi + 1).sum() >= 200))
            c = o["clicks"].get(str(k))
            if c is None or int(k) == int(o["prompt_kf"]):
                continue
            x, y = c; win = L[max(0, y - 3):y + 4, max(0, x - 3):x + 4]
            ok = bool((win == oi + 1).any() and not np.isin(win, [j + 1 for j in range(len(names)) if j != oi]).all())
            hits.append(dict(kf=int(k), hit=ok, label_at_click=int(L[y, x])))
        r = sum(h["hit"] for h in hits) / max(1, len(hits))
        per[nm] = dict(scored=len(hits), hits=int(sum(h["hit"] for h in hits)), ratio=round(r, 3), detail=hits, mask_present_kf_share=round(float(np.mean(cov)), 3))
    npass = sum(v["ratio"] >= 0.70 for v in per.values())
    wjson(SEG / "g1.json", dict(made=now(), rule="click (+-3 px) inside the object's label and not owned only by other IDs; prompt kf excluded",
                                per_object=per, n_objects=len(names), n_ratio_ge_70=npass, share=round(npass / len(names), 3),
                                g1_pass=bool(npass / len(names) >= 0.80)))
    print(json.dumps({k: (v["hits"], v["scored"], v["mask_present_kf_share"]) for k, v in per.items()}), npass)


if __name__ == "__main__":
    main()

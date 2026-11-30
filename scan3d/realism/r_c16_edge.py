#!/usr/bin/env python3
"""realism_20261129 c16 - N2 edge-overlap ruler (gate: runs/realism_20261129/c16/GATE.md). Light GPU render, no training.

Frames: the 161 G1 held-out partner frames (appear/common.partner_frames 'partner', ba2 poses, cams() K, 960x540), render = r_v2.Map
(same rasteriser / ISP rule as the ruler; R_NO_ISP from the environment as in the other score calls).
Per frame: grey uint8 of photo and render (render outside the valid area replaced by the photo, as r_heldout), fixed Gaussian blur
(5x5, sigma 1.0) then cv2.Canny(50, 150) on both. Counted area = vmask eroded by a further 5x5 (no border edges).
  precision = render-edge px within 1 px (3x3 neighbourhood, i.e. chessboard distance <= 1) of a photo edge / render-edge px
  recall    = photo-edge px within 1 px of a render edge / photo-edge px
  F1 = 2 P R / (P + R) per frame (0 if no edges); map score = mean over frames.
Controls on the map named base_s0 (same frames): shift2 = render translated 2 px to the right (border replicated) before compositing;
  down4 = render INTER_AREA-downsampled x4 and INTER_LINEAR-upsampled back. Each control passes if F1(base_s0) - F1(control) > 3 x SD of
  the per-map mean F1 over base_s0..s4 (ddof 1). Adopt for LOGGING ONLY if both pass, else drop N2.
  python r_c16_edge.py OUT.json name=path/gaussians.pt [...]           (base_s0 first; --test N: N frames, photo-only CPU self-test)
"""
import json, sys, time
from pathlib import Path

import cv2
import numpy as np

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))
SEEDS = ["base_s0", "base_s1", "base_s2", "base_s3", "base_s4"]
CANNY = (50, 150); BLUR = ((5, 5), 1.0)


def edges(g):
    return cv2.Canny(cv2.GaussianBlur(g, BLUR[0], BLUR[1]), CANNY[0], CANNY[1]) > 0


def f1(er, ep, area):
    k = np.ones((3, 3), np.uint8)
    er = er & area; ep = ep & area; nr, npp = int(er.sum()), int(ep.sum())
    if nr == 0 or npp == 0:
        return 0.0, 0.0, 0.0
    P = float((er & cv2.dilate(ep.astype(np.uint8), k).astype(bool)).sum() / nr)
    R = float((ep & cv2.dilate(er.astype(np.uint8), k).astype(bool)).sum() / npp)
    return (2 * P * R / (P + R) if P + R > 0 else 0.0), P, R


def grey(rgb_u8):
    return cv2.cvtColor(rgb_u8, cv2.COLOR_RGB2GRAY)


def compose(r, photo, vm):
    return np.where(vm[..., None], r, photo)


def shift2(r):
    return cv2.warpAffine(r, np.float32([[1, 0, 2], [0, 1, 0]]), (r.shape[1], r.shape[0]), borderMode=cv2.BORDER_REPLICATE)


def down4(r):
    H, W = r.shape[:2]
    return cv2.resize(cv2.resize(r, (W // 4, H // 4), interpolation=cv2.INTER_AREA), (W, H), interpolation=cv2.INTER_LINEAR)


def overlay(photo, ep, er):
    o = (photo * 0.35).astype(np.uint8); o[ep] = (255, 60, 60); o[er] = (60, 255, 60); o[ep & er] = (255, 255, 0)
    return o


def main():
    from r_v2 import REC_IMG, Map, cams, partner_frames, vmask
    args = sys.argv[1:]; test = 0
    if "--test" in args:
        i = args.index("--test"); test = int(args[i + 1]); del args[i:i + 2]
    outp = Path(args.pop(0)); maps = dict(s.split("=", 1) for s in args); t0 = time.time()
    kf, _, K, (W, H), c0 = cams(); vm = vmask(c0, W, H); area = cv2.erode(vm.astype(np.uint8), np.ones((5, 5), np.uint8)).astype(bool)
    fr, TF = partner_frames(); fr = [f for f, k in fr if k == "partner"]
    if test:
        fr = fr[:test]
    photos = [cv2.cvtColor(cv2.imread(str(REC_IMG / f"{f:05d}.jpg")), cv2.COLOR_BGR2RGB) for f in fr]
    pedge = [edges(grey(p)) for p in photos]
    outp.parent.mkdir(parents=True, exist_ok=True); imdir = outp.parent / "edge_examples"; imdir.mkdir(exist_ok=True)
    ex = set(fr[j] for j in np.linspace(0, len(fr) - 1, min(3, len(fr))).round().astype(int))
    per, info = {}, {}
    if test:   # CPU self-test: photo vs its own shift / blur (render replaced by the photo), checks the F1 code only
        for nm, fn in (("photo_self", lambda x: x), ("photo_shift2", shift2), ("photo_down4", down4)):
            per[nm] = [f1(edges(grey(compose(fn(p), p, vm))), pe, area) for p, pe in zip(photos, pedge)]
    else:
        import torch
        for nm, p in maps.items():
            mp = Map(p); info[nm] = mp.info; variants = {nm: lambda x: x}
            if nm == "base_s0":
                variants.update({"base_s0_shift2": shift2, "base_s0_down4": down4})
            for v in variants:
                per[v] = []
            for i, f in enumerate(fr):
                rgb, _, _ = mp.render(np.linalg.inv(TF[f]), K, ed=False); r = (rgb.cpu().numpy() * 255 + 0.5).astype(np.uint8)
                for v, fn in variants.items():
                    er = edges(grey(compose(fn(r), photos[i], vm))); per[v].append(f1(er, pedge[i], area))
                    if f in ex:
                        cv2.imwrite(str(imdir / f"{f:05d}_{v}.jpg"), cv2.cvtColor(overlay(photos[i], pedge[i] & area, er & area), cv2.COLOR_RGB2BGR),
                                    [cv2.IMWRITE_JPEG_QUALITY, 88])
            print(nm, {v: round(float(np.mean([x[0] for x in per[v]])), 4) for v in variants}, flush=True)
            del mp; torch.cuda.empty_cache()
    table = {v: dict(f1=float(np.mean([x[0] for x in L])), precision=float(np.mean([x[1] for x in L])), recall=float(np.mean([x[2] for x in L])), n=len(L))
             for v, L in per.items()}
    verdict = {}
    have = [s for s in SEEDS if s in table]
    if len(have) >= 2:
        sd = float(np.std([table[s]["f1"] for s in have], ddof=1)); verdict = dict(sd5_ddof1=sd, n_seeds=len(have))
        for c in ("shift2", "down4"):
            k = f"base_s0_{c}"
            if k in table and "base_s0" in table:
                d = table["base_s0"]["f1"] - table[k]["f1"]
                x = np.array([a[0] for a in per["base_s0"]]) - np.array([a[0] for a in per[k]])
                verdict[c] = dict(drop=d, need=3 * sd, ok=bool(d > 3 * sd), paired_se=float(x.std(ddof=1) / np.sqrt(len(x))))
        if "shift2" in verdict and "down4" in verdict and len(have) == 5:   # the gate needs all 5 seeds
            verdict["adopt_logging_only"] = bool(verdict["shift2"]["ok"] and verdict["down4"]["ok"])
    o = dict(made=time.strftime("%F %T"), script=__file__, rules=__doc__, gate="runs/realism_20261129/c16/GATE.md",
             inputs=dict(maps=maps, images=str(REC_IMG), poses="ba2 partner (G1)", n_frames=len(fr)), canny=CANNY, blur=BLUR, test=test,
             info=info, table=table, verdict=verdict,
             decision=("ADOPT N2 for logging only" if verdict.get("adopt_logging_only") else
                       ("DROP N2" if "adopt_logging_only" in verdict else "incomplete")), runtime_s=round(time.time() - t0, 1))
    outp.write_text(json.dumps(o, indent=1))
    np.savez_compressed(outp.with_suffix(".npz"), frames=np.array(fr), **{v: np.array(L) for v, L in per.items()})
    print(json.dumps(dict(table=table, verdict=verdict, decision=o["decision"]), indent=1))


if __name__ == "__main__":
    main()

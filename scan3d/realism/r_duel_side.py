#!/usr/bin/env python3
"""realism_20261129 blind side-view duel CAND vs base_s0 (generalised from the c05 duel, ORCH v5 11-30). 16 pairs: 8 RULER_v2 side renders
(V2DIR/CAND_sideNNN.jpg vs v2/base/base_s0_sideNNN.jpg, NNN = 000..175 step 25) + 6 r_views off-path views (VIEWSDIR/v07..v12.png vs
c00/views_base_s0/vXX.png) + 2 controls (identical pair = side050 base twice; blur pair = v08 base sharp vs Gaussian-blurred sigma 3).
Order and left/right shuffled with random.Random(SEED). Writes OUTDIR/pair_NN.jpg (960x540 | 960x540) and the HIDDEN key
OUTDIR/../<OUTDIR name>_key.json (c05: SEED 20261150 -> c05/duel + c05/duel_key.json).
  python r_duel_side.py CAND V2DIR VIEWSDIR OUTDIR SEED [--ref-v2 DIR] [--ref-views DIR] [--ref NAME]
"""
import json, random, sys, time
from pathlib import Path

import cv2
import numpy as np

R = Path(__file__).resolve().parent.parent / "runs/realism_20261129"


def main():
    a = sys.argv; arg = lambda k, d: a[a.index(k) + 1] if k in a else d  # noqa: E731
    cand, v2d, vwd, out, seed = a[1], Path(a[2]), Path(a[3]), Path(a[4]), int(a[5])
    ref = arg("--ref", "base_s0"); rv2 = Path(arg("--ref-v2", str(R / "v2/base"))); rvw = Path(arg("--ref-views", str(R / "c00/views_base_s0")))
    pairs = [(f"side{i:03d}", rv2 / f"{ref}_side{i:03d}.jpg", v2d / f"{cand}_side{i:03d}.jpg") for i in range(0, 200, 25)]
    pairs += [(f"v{i:02d}", rvw / f"v{i:02d}.png", vwd / f"v{i:02d}.png") for i in range(7, 13)]
    miss = [str(p) for _, x, y in pairs for p in (x, y) if not p.exists()]
    if miss:
        raise SystemExit(f"missing inputs: {miss}")
    rng = random.Random(seed); out.mkdir(parents=True, exist_ok=True)
    items = [("real", n, x, y) for n, x, y in pairs] + [("control_identical", pairs[2][0], pairs[2][1], pairs[2][1]), ("control_blur", pairs[9][0], pairs[9][1], None)]
    rng.shuffle(items)

    def rd(p):
        im = cv2.imread(str(p)); assert im is not None, p; return cv2.resize(im, (960, 540))
    key = []
    for k, (kind, n, x, y) in enumerate(items, 1):
        ia = rd(x); ib = rd(y) if y is not None else cv2.GaussianBlur(ia, (0, 0), 3)
        la, lb = (ref, cand) if kind == "real" else (("same", "same") if kind == "control_identical" else ("sharp", "blurred"))
        if rng.random() < 0.5:
            ia, ib, la, lb = ib, ia, lb, la
        bar = np.full((540, 12, 3), 255, np.uint8); im = np.hstack([ia, bar, ib])
        cv2.putText(im, "A", (12, 40), cv2.FONT_HERSHEY_SIMPLEX, 1.2, (0, 255, 255), 3); cv2.putText(im, "B", (984, 40), cv2.FONT_HERSHEY_SIMPLEX, 1.2, (0, 255, 255), 3)
        cv2.imwrite(str(out / f"pair_{k:02d}.jpg"), im, [cv2.IMWRITE_JPEG_QUALITY, 90])
        key.append(dict(pair=k, kind=kind, view=n, A=la, B=lb))
    kp = out.parent / f"{out.name}_key.json"
    kp.write_text(json.dumps(dict(made=time.strftime("%F %T"), note="HIDDEN KEY", cand=cand, ref=ref, seed=seed,
                                  inputs=dict(v2=str(v2d), views=str(vwd), ref_v2=str(rv2), ref_views=str(rvw)), pairs=key), indent=1))
    print(len(key), "pairs ->", out, "key", kp)


if __name__ == "__main__":
    main()

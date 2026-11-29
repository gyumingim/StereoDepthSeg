#!/usr/bin/env python3
"""realism_20261129 fixed 12-view gallery: true gsplat render (r_heldout.render_fn: 2DGS/3DGS, antialiased flag, ISP novel-view) of a
gaussians.pt at the 12 frozen viewpoints (runs/realism_20261129/ruler/views.json = copy of site/view_compare/views.json made by the
Spark step: 6 on-path keyframe poses + 6 off-path 30 cm / 20 deg). Writes OUTDIR/vXX.png (960x540) + OUTDIR/thumbs.jpg (4x3 sheet).
  python r_views.py OUTDIR path/gaussians.pt [views.json]
"""
import json, sys
from pathlib import Path

import cv2
import numpy as np

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE)); sys.path.insert(0, str(HERE.parent / "gsmap"))
from r_heldout import render_fn  # noqa: E402

VIEWS = HERE.parent / "runs/realism_20261129/ruler/views.json"


def main():
    import torch
    out = Path(sys.argv[1]); out.mkdir(parents=True, exist_ok=True)
    vj = json.loads(Path(sys.argv[3] if len(sys.argv) > 3 else VIEWS).read_text())
    ck = torch.load(sys.argv[2], map_location="cpu", weights_only=False); rf, info = render_fn(ck, "cuda"); del ck
    K = torch.tensor(vj["K"]).float().cuda()[None]; th = []
    with torch.no_grad():
        for v in vj["views"]:
            vm = torch.from_numpy(np.linalg.inv(np.array(v["T"], np.float64))).float().cuda()[None]
            rgb, al = rf(vm, K); im = (rgb.cpu().numpy()[..., ::-1] * 255 + 0.5).clip(0, 255).astype(np.uint8)
            cv2.imwrite(str(out / f"{v['id']}.png"), im)
            t = cv2.resize(im, (320, 180), interpolation=cv2.INTER_AREA)
            cv2.putText(t, f"{v['id']} {v['kind']}", (6, 18), cv2.FONT_HERSHEY_SIMPLEX, 0.5, (255, 255, 255), 1, cv2.LINE_AA)
            th.append(t)
    rows = [np.concatenate(th[i:i + 4], 1) for i in range(0, len(th), 4)]
    cv2.imwrite(str(out / "thumbs.jpg"), np.concatenate(rows, 0), [cv2.IMWRITE_JPEG_QUALITY, 88])
    (out / "info.json").write_text(json.dumps(dict(gaussians=sys.argv[2], views=str(VIEWS), **info), indent=1))
    print("ok", out, info)


if __name__ == "__main__":
    main()

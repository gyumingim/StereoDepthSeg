#!/usr/bin/env python3
"""realism 11-30 ORCH v5: render chosen OPEN side poses (index into ruler_v2 side_poses open set, as in r_v2 per-pose data) for several maps,
side by side, for an eye check of the worst poses.   python r_pose_render.py OUT.jpg "199,104,112" name=gaussians.pt [...]"""
import sys
from pathlib import Path
import cv2, numpy as np
sys.path.insert(0, str(Path(__file__).resolve().parent))
import r_v2 as V
out, idx = Path(sys.argv[1]), [int(x) for x in sys.argv[2].split(",")]
maps = dict(s.split("=", 1) for s in sys.argv[3:])
sp = np.load(V.RV / "side_poses.npz"); K = sp["K"]; P = sp["T"][sp["open"]]
rows = []
for nm, p in maps.items():
    mp = V.Map(p); ims = []
    for i in idx:
        rgb, _, _ = mp.render(np.linalg.inv(P[i]), K, ed=False)
        im = (np.clip(rgb.cpu().numpy() if hasattr(rgb, "cpu") else rgb, 0, 1) * 255).astype(np.uint8)
        im = cv2.cvtColor(im, cv2.COLOR_RGB2BGR); cv2.putText(im, f"{nm} pose {i}", (10, 30), cv2.FONT_HERSHEY_SIMPLEX, 0.9, (0, 255, 255), 2); ims.append(im)
    rows.append(np.hstack(ims)); del mp
cv2.imwrite(str(out), np.vstack(rows), [cv2.IMWRITE_JPEG_QUALITY, 88]); print("wrote", out)

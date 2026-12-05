#!/usr/bin/env python3
"""plane_v1 diagnostic: per-SAM-segment plane from MVSA (plane_v1/room1*/segs.npz) vs the room1 (FFS+BA2) surface the same segment was
assigned to (room1_20261204 seg_assign + surfaces.json). Segment order is identical (deterministic seg_masks over the same keyframes).
Also FFS per-segment own planes vs their own surface (reference scatter).  python p_segscatter.py PLANE_ROOM1_DIR"""
import json, sys
from pathlib import Path
import numpy as np

S = Path(__file__).resolve().parent.parent; R1 = S / "runs/room1_20261204"; NEW = Path(sys.argv[1])
a = np.load(R1 / "segs.npz"); b = np.load(NEW / "segs.npz"); sa = np.load(R1 / "seg_assign.npz")["surf_of"]
surf = {s["id"]: s for s in json.loads((R1 / "surfaces.json").read_text())["surfaces"]}
assert len(a["kf"]) == len(b["kf"]) and (a["kf"] == b["kf"]).all() and (a["j"] == b["j"]).all()
C = np.load(S / "runs/gsmap_20261125_121801_v2/ba_partners2/run/dump_ba/cams.npz")["T"][:, :3, 3]


def dev(own, N, O, ci):
    out = []
    for q in np.nonzero(own & (sa >= 0))[0]:
        s = surf[int(sa[q])]; n0 = np.array(s["n"]); o0 = s["o"]; n = N[q]; o = O[q]
        if n @ n0 < 0:
            n, o = -n, -o
        ang = np.degrees(np.arccos(np.clip(n @ n0, -1, 1)))
        c = C[ci[q]]  # offset difference measured at the camera's foot point on the plane (distance-dependent)
        p = c - (c @ n0 + o0) * n0; doff = abs(p @ n + o)
        out.append((ang, doff * 100, int(a["cls"][q])))
    return np.array(out)


res = {}
for nm, D in (("ffs", a), ("mvsa", b)):
    d = dev(D["own"].astype(bool), D["n"], D["o"], D["ci"])
    res[nm] = dict(n=len(d), ang_med=round(float(np.median(d[:, 0])), 2), ang_p90=round(float(np.percentile(d[:, 0], 90)), 2),
                   ang_lt3=round(float((d[:, 0] < 3).mean()), 3), off_med_cm=round(float(np.median(d[:, 1])), 2), off_p90_cm=round(float(np.percentile(d[:, 1], 90)), 2),
                   wall_ang_med=round(float(np.median(d[d[:, 2] != 1, 0])), 2), floor_ang_med=round(float(np.median(d[d[:, 2] == 1, 0])), 2),
                   rms_cm_med=round(float(np.median(D["rms_cm"][D["own"].astype(bool)])), 2))
print(json.dumps(res, indent=1)); (NEW / "segscatter.json").write_text(json.dumps(dict(rule=__doc__, res=res), indent=1))

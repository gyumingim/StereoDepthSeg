#!/usr/bin/env python3
"""plane_v1 diagnostic: BA2 sparse relative error on SNAPPED px (code 2) of the 30 metric test kf, raw MVSA vs snapped depth, split by the
snap-plane kind of the SAM segment (1 = global refit room1 surface, 2 = own per-frame MVSA plane) and by class.  python p_snapba.py DEPTH_PE"""
import json, sys
from pathlib import Path
import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parent)); sys.path.insert(0, str(Path(__file__).resolve().parent.parent / "room1"))
from m_common import *  # noqa
from m_run_mvsa import test_set
import r1_common as RC
from r1_segs import seg_masks

ped = Path(sys.argv[1]); kf, T, K, W, H, vm = cams(); P = np.load(OUT / "plane_v1/planes.npz")
kind = {(int(k), int(j)): int(c) for k, j, c in zip(P["kf"], P["j"], P["kind"])}; acc = {}
for i in test_set(kf):
    Zr = np.load(OUT / "depth_all" / f"{i:05d}.npz")["Z"].astype(np.float64); f = np.load(ped / f"{i:05d}.npz"); Zn = f["Z"].astype(np.float64); C = f["C"]
    Zb = sparse(i, H, W); ok = np.isfinite(Zb) & (C == 2); cls, inst, icls, sc = RC.planar_label(i, H, W)
    for j, c, m in seg_masks(i, H, W, cls, inst, icls):
        s = ok & m
        if not s.any():
            continue
        key = f"kind{kind.get((int(i), int(j)), 0)}_{RC.GROUP[int(c)]}"; a = acc.setdefault(key, [[], []])
        a[0].append(np.abs(Zr[s] - Zb[s]) / Zb[s]); a[1].append(np.abs(Zn[s] - Zb[s]) / Zb[s])
res = {k: dict(n=int(sum(len(x) for x in v[0])), raw_med=round(float(np.median(np.concatenate(v[0]))) * 100, 3), snap_med=round(float(np.median(np.concatenate(v[1]))) * 100, 3),
               raw_p90=round(float(np.percentile(np.concatenate(v[0]), 90)) * 100, 3), snap_p90=round(float(np.percentile(np.concatenate(v[1]), 90)) * 100, 3)) for k, v in sorted(acc.items())}
print(json.dumps(res, indent=1)); (OUT / "plane_v1/snapba.json").write_text(json.dumps(dict(rule=__doc__, res_percent=res), indent=1))

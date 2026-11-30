#!/usr/bin/env python3
"""realism_20261129: RULER_v2 G3 terms (hole / floater / needle / behind) at chosen OPEN side-pose indices (index into per_pose, 0..199 =
side_poses.npz["open"] order), for named v2 jsons (looked up in v2/<cycle dir> then v2/base). c05b gate: report poses 186/189/190 separately.
  python r_pose_terms.py OUT.json POSES(comma) NAME=path/to/name.json ...
"""
import json, sys, time
from pathlib import Path

import numpy as np

R = Path(__file__).resolve().parent.parent / "runs/realism_20261129"


def main():
    out, poses = Path(sys.argv[1]), [int(x) for x in sys.argv[2].split(",")]
    bm = json.loads((R / "ruler_v2/build.json").read_text())["pose_meta"]; op = np.load(R / "ruler_v2/side_poses.npz")["open"]
    res = dict(made=time.strftime("%F %T"), poses={})
    js = {nm: json.loads(Path(p).read_text()) for nm, p in (a.split("=", 1) for a in sys.argv[3:])}
    for i in poses:
        m = bm[int(op[i])]; row = dict(side_pose=int(op[i]), anchor_kf=m.get("anchor_kf"), d_m=m.get("d"), yaw_deg=m.get("yaw_deg"))
        for nm, j in js.items():
            row[nm] = {k: float(j["per_pose"][k][i]) for k in ("hole", "floater", "needle", "behind")}
        res["poses"][str(i)] = row
        print(i, {k: v for k, v in row.items()})
    res["inputs"] = {nm: p for nm, p in (a.split("=", 1) for a in sys.argv[3:])}
    out.write_text(json.dumps(res, indent=1))


if __name__ == "__main__":
    main()

#!/usr/bin/env python3
"""realism_20261129: list of photo-only extra training views for gsm_train --extra-views (CPU, tiny).
Candidates = ba2 BA frames (ba_partners2/poses_all.npz, src 'ba') that are not keyframes and not one of the 161 ruler partner frames,
and are more than GAP frame indices away from every ruler frame (so the held-out photos keep no near-duplicate training neighbour),
then every STRIDE-th. Images = the undistorted 960x540 jpg of every BA frame (appear/common.REC_IMG, same Kr as the dump).
  python r_extra.py OUT.npz [GAP=3] [STRIDE=1]
"""
import json, sys, time
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parent.parent / "appear"))
from common import REC_IMG, cams, partner_frames  # noqa: E402


def main():
    out = Path(sys.argv[1]); gap = int(sys.argv[2]) if len(sys.argv) > 2 else 3; stride = int(sys.argv[3]) if len(sys.argv) > 3 else 1
    kf = set(int(x) for x in cams()[0]); fr, TF = partner_frames(); rul = np.array(sorted(f for f, k in fr if k == "partner"))
    cand = sorted(f for f in TF if f not in kf and f not in set(rul.tolist()))
    keep = [f for f in cand if np.abs(rul - f).min() > gap][::stride]
    keep = [f for f in keep if (REC_IMG / f"{f:05d}.jpg").exists()]
    np.savez(out, frames=np.array(keep), T=np.stack([TF[f] for f in keep]), imgdir=str(REC_IMG))
    meta = dict(made=time.strftime("%F %T"), script=__file__, gap=gap, stride=stride, n_candidates=len(cand), n_kept=len(keep),
                n_ruler=len(rul), min_dist_to_ruler=int(min(np.abs(rul - f).min() for f in keep)) if keep else None)
    out.with_suffix(".json").write_text(json.dumps(meta, indent=1)); print(json.dumps(meta))


if __name__ == "__main__":
    main()

#!/usr/bin/env python3
"""realism 11-30 c22 (GV ruler): write the FIXED pose list runs/realism_20261129/c22/poses.json once, before any capture. CPU only.
 (a) 24 G1 held-out partner frames (r_heldout order = appear/common.partner_frames 'partner' list, 161 frames, ba2 poses):
     list indices 0, 7, 14, ..., 154, 161 -> 161 does not exist (last index is 160) and is clamped to 160. ids h00..h23.
 (b) the 12 view_compare poses (site/view_compare/views.json, v01..v12; on = keyframe pose with photo_vXX.png, off = no photo).
Every pose: T = camera-to-world 4x4 (OpenCV camera x right, y down, z forward; ba2 world, y down), K 3x3, W, H (= dump_ba cams.npz Kr /
size, the intrinsics r_heldout renders with), photo path (or null). Refuses to overwrite an existing poses.json (fixed list).
  python r_gv_poses.py [OUT]
"""
import hashlib, json, sys, time
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parent.parent / "appear"))
from common import DUMP, POSE_SETS, REC_IMG, cams, partner_frames  # noqa: E402

S = Path(__file__).resolve().parent.parent
OUT = Path(sys.argv[1]) if len(sys.argv) > 1 else S / "runs/realism_20261129/c22/poses.json"
VCJ = Path("/mnt/c/Users/a3162/scan3d_handoff/site/view_compare/views.json")


def main():
    assert not OUT.exists(), f"{OUT} exists (fixed list, never rewritten)"
    kf, _, K, (W, H), _ = cams()
    fr, TF = partner_frames(); fr = [f for f, k in fr if k == "partner"]
    assert len(fr) == 161, len(fr)
    want = list(range(0, 162, 7)); idx = [min(i, len(fr) - 1) for i in want]
    assert len(idx) == 24 and len(set(idx)) == 24
    poses = []
    for j, i in enumerate(idx):
        f = fr[i]; ph = REC_IMG / f"{f:05d}.jpg"; assert ph.exists(), ph
        poses.append(dict(id=f"h{j:02d}", kind="photo", g1_index=i, frame=int(f), T=np.asarray(TF[f], float).tolist(), photo=str(ph)))
    vj = json.load(open(VCJ))
    assert (vj["W"], vj["H"]) == (W, H) and np.abs(np.array(vj["K"]) - K).max() < 1e-5, "views.json intrinsics differ from cams.npz Kr"
    for v in vj["views"]:
        ph = VCJ.parent / Path(v["photo"]).name if v.get("photo") else None
        poses.append(dict(id=v["id"], kind="view_" + v["kind"], kf=v["kf"], T=v["T"], photo=str(ph) if ph else None))
    res = dict(made=time.strftime("%F %T"), script=__file__, rules=__doc__, W=W, H=H, K=np.asarray(K, float).tolist(),
               inputs=dict(cams=str(DUMP / "cams.npz"), poses=str(POSE_SETS["ba2"]), photos=str(REC_IMG), views=str(VCJ),
                           views_made=vj["made"], g1_indices_wanted=want, g1_indices_used=idx, n_g1=len(fr)),
               poses=poses)
    OUT.parent.mkdir(parents=True, exist_ok=True); b = json.dumps(res, indent=1).encode()
    tmp = OUT.with_name(OUT.name + ".part"); tmp.write_bytes(b); tmp.replace(OUT)
    print(OUT, len(poses), "poses sha256", hashlib.sha256(b).hexdigest())


if __name__ == "__main__":
    main()

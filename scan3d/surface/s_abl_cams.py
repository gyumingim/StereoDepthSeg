#!/usr/bin/env python3
"""surface_20261205 ablation: the 3 fixed render cameras (picked once, reused for every arm) -> OUT_DIR/cam{0,1,2}.json + cams.json.
cam0 = site/neural/v2_rgb.json as is. cam1, cam2 = BA2 keyframe poses (dump_ba T cam->world, same world frame as the MonoSDF meshes) of the
given keyframe orders (default 444, 348 = the two depth-check frames of run_E/F_post), with cam0's K (960x480, fx 415.7, wide view).
python s_abl_cams.py OUT_DIR [--kf 444,348]"""
import argparse, json, sys, time
from pathlib import Path
import numpy as np
sys.path.insert(0, str(Path(__file__).resolve().parent.parent / "mvsa"))
from m_common import cams  # noqa

V2CAM = Path("/mnt/c/Users/a3162/scan3d_handoff/site/neural/v2_rgb.json")


def main():
    ap = argparse.ArgumentParser(); ap.add_argument("out"); ap.add_argument("--kf", default="444,348"); a = ap.parse_args()
    out = Path(a.out); out.mkdir(parents=True, exist_ok=True)
    c0 = json.loads(V2CAM.read_text()); kf, T, K, W, H, vm = cams(); allc = []
    allc.append(dict(name="cam0", src=str(V2CAM), cam_world=c0["cam_world"], R_c2w=c0["R_c2w"], K=c0["K"]))
    for j, ci in enumerate(int(x) for x in a.kf.split(",")):
        allc.append(dict(name=f"cam{j + 1}", src=f"BA2 keyframe order {ci} (kf id {int(kf[ci])})", cam_world=T[ci][:3, 3].tolist(), R_c2w=T[ci][:3, :3].tolist(), K=c0["K"]))
    for c in allc:
        (out / f"{c['name']}.json").write_text(json.dumps(dict(c, made=time.strftime("%F %T")), indent=1))
    (out / "cams.json").write_text(json.dumps(dict(made=time.strftime("%F %T"), script=__file__, rule=__doc__, cams=allc), indent=1))
    print(json.dumps(allc))


if __name__ == "__main__":
    main()

#!/usr/bin/env python3
"""room1 phase B: make the SAM 3D pointmap from MoGe-2 depth (sam3d/s3d_pointmap.py output) in OUR camera:
z = s * z_moge with s = median(Z_ffs / z_moge) over FFS F == 1 px of the keyframe, then X, Y back-projected with our Kr (dump_ba cams.npz)
instead of MoGe's own estimated intrinsics (MoGe's focal differs -> objects off-centre were shifted sideways). SAM 3D's layout then comes
out ~ in metres in our camera frame (OpenCV axes; s3d_run converts to PyTorch3D).
  py.sh r1_pm_scale.py RAW_DIR OUT_DIR   -> OUT_DIR/pm_<kf>.npz (points * s, + scale, n_px), OUT_DIR/scales.json"""
import sys, json, time
import numpy as np
from pathlib import Path
from r1_common import ffs_load, jdump, cams

raw, out = Path(sys.argv[1]), Path(sys.argv[2]); out.mkdir(parents=True, exist_ok=True); res = {}
_, _, K, W, H, _ = cams(); yy, xx = np.mgrid[0:H, 0:W].astype(np.float64)
for f in sorted(raw.glob("pm_*.npz")):
    kf = int(f.stem[3:]); d = dict(np.load(f)); P = d["points"]; Z, mt = ffs_load(kf)
    ok = mt & np.isfinite(P).all(-1) & (P[..., 2] > 0.05)
    s = float(np.median(Z[ok] / P[..., 2][ok])); r = np.abs(s * P[..., 2][ok] - Z[ok]) / Z[ok]
    z = s * P[..., 2]
    d["points"] = np.stack([(xx - K[0, 2]) / K[0, 0] * z, (yy - K[1, 2]) / K[1, 1] * z, z], -1).astype(np.float32)
    d["scale"] = s; d["n_px"] = int(ok.sum()); d["K_used"] = K
    np.savez_compressed(out / f.name, **d)
    res[kf] = dict(scale=round(s, 4), n_px=int(ok.sum()), med_rel_err_after=round(float(np.median(r)), 4))
jdump(dict(made=time.strftime("%F %T"), rule="z = s * z_moge2, s = median(Z_ffs / z_moge2) over FFS F==1 px; X,Y from our Kr", raw=str(raw), per_kf=res), out / "scales.json")
print(json.dumps(res))

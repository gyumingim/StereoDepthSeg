#!/usr/bin/env python3
"""realism_20261129: export a gaussians.pt (2DGS or 3DGS) to SPZ v2 for the Spark viewer (site/walk2.html, view_compare.html).
Same encoding as gsmap/gsm_walk2_export.write_spz (positions 24-bit fixed point, 12 frac bits, u8 alpha/colour/scale/rotation, SH u8),
except the 3rd scale axis is kept for 3DGS (2DGS: exact 0 like the Spark-step export). CPU only.
ISP maps: colours are exported as trained (the per-camera CRF / vignetting are not baked; stated in meta).
  python r_export.py path/gaussians.pt OUTDIR      -> OUTDIR/splat_sh3.spz, OUTDIR/splat_lite_sh1.spz (400k), OUTDIR/meta.json
"""
import gzip, json, struct, sys, time
from pathlib import Path

import numpy as np


def write_spz(path, mean, sh0, shN, op_logit, log_s, quat_wxyz, deg, surfel, frac_bits=12):
    n = len(mean)
    head = struct.pack("<IIIBBBB", 0x5053474E, 2, n, deg, frac_bits, 0, 0)
    fx = np.round(mean.astype(np.float64) * (1 << frac_bits)).astype(np.int64)
    assert np.abs(fx).max() < (1 << 23), "position out of 24-bit range"
    fx = (fx & 0xFFFFFF).astype(np.uint32)
    pos = np.stack([fx & 0xFF, (fx >> 8) & 0xFF, (fx >> 16) & 0xFF], -1).astype(np.uint8).reshape(n, 9)
    alpha = np.clip(1 / (1 + np.exp(-op_logit)) * 255 + 0.5, 0, 255).astype(np.uint8)
    col = np.clip(sh0 * (0.15 * 255) + 127.5 + 0.5, 0, 255).astype(np.uint8)
    sc = np.clip((log_s + 10) * 16 + 0.5, 0, 255).astype(np.uint8)
    if surfel:
        sc[:, 2] = 0
    q = quat_wxyz / np.linalg.norm(quat_wxyz, axis=1, keepdims=True)
    q = q * np.where(q[:, :1] < 0, -1, 1)
    rot = np.clip(np.round(q[:, 1:] * 127.5 + 127.5), 0, 255).astype(np.uint8)
    parts = [head, pos.tobytes(), alpha.tobytes(), col.tobytes(), sc.tobytes(), rot.tobytes()]
    if deg > 0:
        k = (deg + 1) ** 2 - 1
        qs = np.round(shN[:, :k, :].astype(np.float64) * 128) + 128
        bucket = np.full((1, k, 1), 16.0); bucket[:, :3] = 8.0
        qs = np.floor((qs + bucket / 2) / bucket) * bucket
        parts.append(np.clip(qs, 0, 255).astype(np.uint8).reshape(n, k * 3).tobytes())
    raw = b"".join(parts); path.write_bytes(gzip.compress(raw, compresslevel=6))
    return len(raw), path.stat().st_size


def main():
    import torch
    ck = torch.load(sys.argv[1], map_location="cpu", weights_only=False); out = Path(sys.argv[2]); out.mkdir(parents=True, exist_ok=True)
    p = {k: v.numpy().astype(np.float32) for k, v in ck["params"].items()}; surfel = bool(ck.get("args", {}).get("surfel", 0))
    m, sh0, shN, op, ls, q = p["means"], p["sh0"][:, 0], p["shN"], p["opacities"], p["scales"], p["quats"]
    meta = dict(made=time.strftime("%F %T"), gaussians=sys.argv[1], surfel=surfel, isp=ck["isp"]["kind"] if ck.get("isp") else None,
                note="ISP per-camera CRF/vignetting not baked" if ck.get("isp") else "")
    meta["full"] = dict(file="splat_sh3.spz", n=len(m), sh=3, bytes=write_spz(out / "splat_sh3.spz", m, sh0, shN, op, ls, q, 3, surfel)[1])
    a = 1 / (1 + np.exp(-op)); s2 = (np.exp(ls[:, :2]).prod(1) if surfel else np.sort(np.exp(ls), 1)[:, 1:].prod(1)); idx = np.argsort(-(a * s2))[:400000]
    meta["lite"] = dict(file="splat_lite_sh1.spz", n=len(idx), sh=1, rule="top-n by alpha x two largest scales product",
                        bytes=write_spz(out / "splat_lite_sh1.spz", m[idx], sh0[idx], shN[idx], op[idx], ls[idx], q[idx], 1, surfel)[1])
    (out / "meta.json").write_text(json.dumps(meta, indent=1)); print(json.dumps(meta))


if __name__ == "__main__":
    main()

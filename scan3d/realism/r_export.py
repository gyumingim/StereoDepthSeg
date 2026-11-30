#!/usr/bin/env python3
"""realism_20261129: export a gaussians.pt (2DGS or 3DGS) to SPZ for the Spark viewer (site/walk2.html, view_compare.html). CPU only.
11-30 (c22): ONE encoder. Everything is written by gsmap/gsm_walk2_export.write_spz with its defaults, i.e. exactly how the base viewer
file walk2/gs2d_sh3.spz was built: SPZ version 3 (rotation smallest-three, 2-bit index + 3 x (sign + 9-bit magnitude)), plain 8-bit SH
(no 5/4-bit buckets), positions 24-bit fixed point (12 frac bits), alpha / colour / scale u8, 3rd scale written as exact 0 (surfel),
and the same alpha cut as gsm_walk2_export.main (Gaussians with u8 alpha 0, i.e. sigmoid(opacity) * 255 + 0.5 < 1, are dropped).
The lite file uses the gsm_walk2_export.main rule too (top-400k by alpha x product of the two largest of the 3 scales, after the cut).
Before 11-30 this file had its own encoder (version 2 rotation, bucketed SH, no alpha cut, 3rd scale kept for 3DGS): files exported before
11-30 are NOT byte-compatible with gs2d_sh3.spz.
3DGS maps: the 3rd scale is now written as 0 as well (write_spz always does; walk2.html surfelize() zeroes it at load anyway).
ISP maps: colours are exported as trained (the per-camera CRF / vignetting are not baked; stated in meta).
  python r_export.py path/gaussians.pt OUTDIR            -> OUTDIR/splat_sh3.spz, OUTDIR/splat_lite_sh1.spz (400k), OUTDIR/meta.json (run_c.sh)
  python r_export.py path/gaussians.pt --flat FILE.spz   -> FILE.spz (full, SH 3) + FILE.json (meta), nothing else. Use for files that
        walk2.html?file= must reach (it only accepts files directly under site/walk2/). Refuses to write the base viewer files
        (walk2/gs2d_sh3.spz, walk2/gs2d_lite_sh1.spz). Written to FILE.spz.part first, then renamed (no half file on power loss).
"""
import json, os, sys, time
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parent.parent / "gsmap"))
from gsm_walk2_export import write_spz  # noqa: E402  (the encoder of walk2/gs2d_sh3.spz)

PROTECTED = {"gs2d_sh3.spz", "gs2d_lite_sh1.spz"}


def load(gs):
    import torch
    ck = torch.load(gs, map_location="cpu", weights_only=False)
    p = {k: v.float().numpy() for k, v in ck["params"].items()}
    surfel = bool(ck.get("args", {}).get("surfel", 0)); deg = int(ck.get("sh_degree", 3))
    m, sh0, shN, op, ls, q = p["means"], p["sh0"][:, 0, :], p["shN"], p["opacities"].reshape(-1), p["scales"], p["quats"]
    al = 1 / (1 + np.exp(-op)); idx = np.nonzero(al * 255 + 0.5 >= 1)[0]          # gsm_walk2_export.main alpha cut
    meta = dict(made=time.strftime("%F %T"), gaussians=str(Path(gs).resolve()), surfel=surfel, sh_degree=deg, n_in=int(len(m)), n_alpha_cut=int(len(m) - len(idx)),
                encoder="gsmap/gsm_walk2_export.write_spz defaults (version 3 rotation, 8-bit SH, 3rd scale 0) + alpha cut u8 alpha 0",
                isp=ck["isp"]["kind"] if ck.get("isp") else None, note="ISP per-camera CRF/vignetting not baked" if ck.get("isp") else "")
    if not surfel:
        meta["note"] = (meta["note"] + "; " if meta["note"] else "") + "3DGS map: 3rd scale written as 0 (write_spz; walk2 surfelize does the same)"
    return (m, sh0, shN, op, ls, q, al, idx), meta


def full(path, d):
    m, sh0, shN, op, ls, q, al, idx = d
    raw, nb = write_spz(path, m[idx], sh0[idx], shN[idx], op[idx], ls[idx], q[idx], 3)
    return dict(n=int(len(idx)), sh=3, raw_bytes=raw, bytes=nb)


def main():
    gs = sys.argv[1]
    if len(sys.argv) == 4 and sys.argv[2] == "--flat":
        out = Path(sys.argv[3]).resolve()
        assert out.suffix == ".spz", "flat output must end in .spz"
        assert out.name not in PROTECTED, f"refusing to overwrite the base viewer file {out.name}"
        out.parent.mkdir(parents=True, exist_ok=True); t0 = time.time()
        d, meta = load(gs)
        tmp = out.with_name(out.name + ".part")
        meta["full"] = dict(file=out.name, **full(tmp, d)); os.replace(tmp, out)
        meta["runtime_s"] = round(time.time() - t0, 1)
        mj = out.with_suffix(".json"); mt = mj.with_name(mj.name + ".part"); mt.write_text(json.dumps(meta, indent=1)); os.replace(mt, mj)
        print(json.dumps(meta), flush=True); return
    assert len(sys.argv) == 3, __doc__
    out = Path(sys.argv[2]); out.mkdir(parents=True, exist_ok=True)
    assert out.resolve() != (Path("/mnt/c/Users/a3162/scan3d_handoff/site/walk2")).resolve(), "OUTDIR mode must not be site/walk2 itself"
    d, meta = load(gs); m, sh0, shN, op, ls, q, al, idx = d
    meta["full"] = dict(file="splat_sh3.spz", **full(out / "splat_sh3.spz", d))
    s2 = np.sort(np.exp(ls), 1)[:, 1:]; score = al * s2[:, 0] * s2[:, 1]
    lite = idx[np.argsort(-score[idx])[:400000]]
    raw, nb = write_spz(out / "splat_lite_sh1.spz", m[lite], sh0[lite], shN[lite], op[lite], ls[lite], q[lite], 1)
    meta["lite"] = dict(file="splat_lite_sh1.spz", n=int(len(lite)), sh=1, rule="top-n by alpha x (two largest scales product), after the alpha cut",
                        raw_bytes=raw, bytes=nb)
    (out / "meta.json").write_text(json.dumps(meta, indent=1)); print(json.dumps(meta))


if __name__ == "__main__":
    main()

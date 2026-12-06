#!/usr/bin/env python3
"""surface_20261205 MonoSDF v2 smoke check: volume-rendered depth of a checkpoint in one keyframe vs MVSA depth.
Keyframe CI (MonoSDF data index), every 4th px of the 480x270 data image; rendered z-depth (model 'depth_values' x r, metres) compared on
FLOOR px = cross-checked MVSA px (depth_all_chk F == 1, sampled at full-res px (2x+1, 2y+1): +0.5 full px vs the half-res ray centre, sub-cm) whose back-projected point is within
3 cm of the plane_v1 floor plane. Reports median / p10 / p90 of (rendered - MVSA) in cm and of the floor-plane offset of the rendered points,
also on all chk px. Run with cwd = monosdf/code.   python s_monosdf_depthchk.py CONF CKPT CI OUT.json"""
import json, sys, time
from pathlib import Path
import numpy as np, torch

sys.path.insert(0, str(Path.cwd())); HERE = Path(__file__).resolve().parent; sys.path.insert(0, str(HERE.parent / "mvsa")); sys.path.insert(0, str(HERE))
from m_common import OUT as MV, cams, jdump  # noqa


def main():
    conf_p, ckpt, ci, outp = sys.argv[1], sys.argv[2], int(sys.argv[3]), sys.argv[4]
    from pyhocon import ConfigFactory
    import utils.general as utils
    conf = ConfigFactory.parse_file(conf_p); dc = conf.get_config("dataset")
    ds = utils.get_class(conf.get_string("train.dataset_class"))(**dc)
    model = utils.get_class(conf.get_string("train.model_class"))(conf=conf.get_config("model")).cuda().eval()
    sd = torch.load(ckpt, map_location="cuda", weights_only=False)["model_state_dict"]; model.load_state_dict({k[7:] if k.startswith("module.") else k: v for k, v in sd.items()})
    meta = json.loads((Path(dc.get_string("data_dir")) / "scan1/meta.json").read_text()); r = float(meta["r"])
    idx, s, gt = ds[ci]; h, w = dc.get_list("img_res"); ys, xs = np.mgrid[0:h:4, 0:w:4]; sel = torch.from_numpy((ys * w + xs).reshape(-1)).long()
    inp = {"intrinsics": s["intrinsics"][None].cuda(), "pose": s["pose"][None].cuda()}; uv = s["uv"][None][:, sel].cuda(); D = []
    for c in torch.split(torch.arange(uv.shape[1]), 1024):
        o = model(dict(inp, uv=uv[:, c]), torch.tensor([ci]).cuda()); D.append(o["depth_values"].detach().reshape(-1).cpu())
    Dr = torch.cat(D).numpy() * r
    kf, T, K, W, H, vm = cams(); nm = f"{int(kf[ci]):05d}"; z = np.load(MV / "depth_all_chk" / f"{nm}.npz")
    X = np.clip(2 * xs + 1, 0, W - 1).reshape(-1); Y = np.clip(2 * ys + 1, 0, H - 1).reshape(-1)  # px centre of the 2x2 block
    Zc = z["Z"][Y, X].astype(np.float64); ok = (z["F"][Y, X] == 1) & np.isfinite(Zc) & (Zc > 0.05) & np.isfinite(Dr)
    pz = np.load(MV / "plane_v1/planes.npz"); n = pz["surf_n"][0]; o_ = float(pz["surf_o"][0])
    C = np.array([t[:3, 3] for t in T]); sg = 1.0 if np.median(C @ n + o_) > 0 else -1.0; n, o_ = n * sg, o_ * sg
    Kx = K; dirc = np.stack([(X - Kx[0, 2]) / Kx[0, 0], (Y - Kx[1, 2]) / Kx[1, 1], np.ones(len(X))], 1); Rw = T[ci][:3, :3]; t0 = T[ci][:3, 3]
    dc_ = (dirc * Zc[:, None]) @ Rw.T + t0
    fl = ok & (np.abs(dc_ @ n + o_) < 0.03); Pr = (dirc * Dr[:, None]) @ Rw.T + t0; dr = Pr @ n + o_
    q = lambda x: dict(n=int(len(x)), p10=round(float(np.percentile(x, 10)), 2), med=round(float(np.median(x)), 2), p90=round(float(np.percentile(x, 90)), 2)) if len(x) else None
    res = dict(ci=ci, kf=int(kf[ci]), floor_rendered_minus_mvsa_cm=q((Dr[fl] - Zc[fl]) * 100), floor_rendered_plane_offset_cm=q(dr[fl] * 100),
               all_chk_rendered_minus_mvsa_cm=q((Dr[ok] - Zc[ok]) * 100), floor_mvsa_depth_m=q(Zc[fl]))
    jdump(dict(made=time.strftime("%F %T"), script=__file__, rule=__doc__, conf=conf_p, ckpt=ckpt, res=res), outp); print(json.dumps(res))


if __name__ == "__main__":
    main()

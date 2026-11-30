#!/usr/bin/env python3
"""realism B03 (11-30): weak-Gaussian removal before a 2k-step refit (gsm_train --init-gs).
usage: r_prune.py IN_gaussians.pt OUT_dir [--min-views 3]
drop = gsm_train floater_mask.npy (free-space check vs FFS) UNION Gaussians visible in < min-views training keyframes.
visible in a keyframe = centre in front (z > 2 cm), inside the valid image area, opacity > 0.05, and not occluded: centre depth
<= rendered expected depth at its pixel x 1.03 + 2 cm (render of the same map). Writes OUT/gaussians.pt (same layout) + OUT/prune.json."""
import json, sys, time
from pathlib import Path
import numpy as np, torch
sys.path.insert(0, str(Path(__file__).resolve().parent.parent / "appear")); sys.path.insert(0, str(Path(__file__).resolve().parent))
from common import cams, vmask  # noqa: E402
from r_v2 import Map  # noqa: E402

src, out = Path(sys.argv[1]), Path(sys.argv[2]); mv = int(sys.argv[sys.argv.index("--min-views") + 1]) if "--min-views" in sys.argv else 3
out.mkdir(parents=True, exist_ok=True); t0 = time.time()
ck = torch.load(src, map_location="cpu", weights_only=False); kf, T, K = ck["kf"], ck["T"], ck["Kr"]; W, H = [int(v) for v in ck["size"]]
test = set(int(x) for x in np.atleast_1d(ck.get("test", [])))
train = [c for c in range(len(kf)) if c not in test]
_, _, _, _, c0 = cams(); vm = torch.from_numpy(vmask(c0, W, H)).cuda()
mp = Map(str(src)); M = mp.m; op = mp.o; cnt = torch.zeros(len(M), dtype=torch.int32, device="cuda")
Kt = torch.from_numpy(np.asarray(K)).float().cuda()
with torch.no_grad():
    for c in train:
        Ti = np.linalg.inv(T[c]); _, ed, al = mp.render(Ti, np.asarray(K)); R = torch.from_numpy(Ti[:3, :3]).float().cuda(); t = torch.from_numpy(Ti[:3, 3]).float().cuda()
        X = M @ R.T + t; z = X[:, 2]; ok = z > 0.02
        u = torch.round(Kt[0, 0] * X[:, 0] / z.clamp(min=1e-3) + Kt[0, 2]).long(); v = torch.round(Kt[1, 1] * X[:, 1] / z.clamp(min=1e-3) + Kt[1, 2]).long()
        ok &= (u >= 0) & (u < W) & (v >= 0) & (v < H); uu, vv = u.clamp(0, W - 1), v.clamp(0, H - 1)
        ok &= vm[vv, uu] & (op > 0.05)
        e = ed[vv, uu]; ok &= (al[vv, uu] < 0.5) | (z <= e * 1.03 + 0.02)
        cnt += ok.int()
cnt = cnt.cpu().numpy(); n = len(cnt)
fm_p = src.with_name("floater_mask.npy"); fm = np.load(fm_p) if fm_p.exists() else np.array([], int)
drop = np.zeros(n, bool); drop[fm] = True; few = cnt < mv; drop |= few
keep = torch.from_numpy(~drop)
ck["params"] = {k: v[keep] for k, v in ck["params"].items()}; ck["b03"] = dict(src=str(src), min_views=mv, n_in=n, n_drop=int(drop.sum()))
torch.save(ck, out / "gaussians.pt")
info = dict(made=time.strftime("%F %T"), src=str(src), min_views=mv, n_in=n, n_floater_mask=int(len(fm)), n_few_views=int(few.sum()),
            n_drop=int(drop.sum()), drop_share=float(drop.mean()), n_out=int((~drop).sum()), view_count_pct=dict(zip(["p1", "p5", "p50"], np.percentile(cnt, [1, 5, 50]).tolist())),
            n_train_views=len(train), runtime_s=round(time.time() - t0, 1))
(out / "prune.json").write_text(json.dumps(info, indent=1)); print(json.dumps(info))

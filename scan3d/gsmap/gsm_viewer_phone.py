"""walk2 phone file rebuild (121801, viewer track V5 / review E2-E4). Own code (formulas from RadSplat max-contribution pruning and a
plain least-squares SH projection; no LightGaussian / Mini-Splatting / Inria code).

  python gsm_viewer_phone.py contrib            GPU (run ONLY through the realism queue, cmd_viewer_contrib.sh). For every training
                                                camera (dump_ba/cams.npz, 494 keyframes, 960x540, Kr) render the same 2DGS with
                                                gsplat rasterization_2dgs, colours = 1 (no SH), and backprop sum(render) -> d/dcolour of
                                                splat i = sum over pixels of its blend weight (opacity x transmittance x kernel) in that
                                                view. Saves per splat: score_max (max over views), score_sum, n_views (weight > 1e-3 px),
                                                and the weighted normal equations of an SH0+SH1 fit to the SH3 colour seen from each
                                                camera (A = sum w b b^T, B = sum w b c^T, b = [C0, -C1 y, C1 z, -C1 x] of the unit
                                                direction camera -> splat, c = SH3 sum before +0.5). -> viewer/phone/contrib.npz (atomic)
  python gsm_viewer_phone.py build NAME [--n=800000] [--rule=contrib|old] [--sh=refit|trunc|3] [--drop=4] [--grid=0.05]
                                                CPU. Subset + SH + path drop -> site/walk2/phone_NAME.spz + viewer/phone/NAME.json
        rule old     = current lite rule (alpha x product of the two largest scales)
        rule contrib = score_max from contrib.npz; splats with score 0 (never seen) go first; optional --grid=G keeps the best splat of
                       every G-metre cell first (coverage guard), then fills by score
        sh refit     = solve the 4x4 system per splat (closed form, ridge 1e-4 x trace); splats without views keep the truncation
        sh trunc     = SH3 cut to SH1 (current lite file); sh 3 = keep SH3
        drop D       = drop splats whose horizontal distance to the walked path (walk_data.json capture polyline on the 5 cm nav grid,
                       same as walk2.html fade) is >= D m or off-grid (walk2 fade makes them alpha 0 anyway); 0 = no drop
Inputs read only. The full-file index set is the same as gsm_walk2_export (u8 alpha >= 1).
"""
import base64, json, os, sys, time
from pathlib import Path
import numpy as np
import torch

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))
V2 = Path.home() / "scanner/StereoDepthSeg-gsmap/scan3d/runs/gsmap_20261125_121801_v2"
GS = V2 / "ffsonly_ba2/b/gs/gaussians.pt"
DUMP = V2 / "ba_partners2/run/dump_ba"
SITE = Path("/mnt/c/Users/a3162/scan3d_handoff/site")
OUTD = HERE.parent / "runs/realism_20261129/viewer/phone"
C0, C1 = 0.28209479177387814, 0.4886025119029199


def opt(name, d):
    for a in sys.argv:
        if a.startswith(f"--{name}="):
            return type(d)(a.split("=", 1)[1])
    return d


def load():
    ck = torch.load(GS, map_location="cpu", weights_only=False)
    p = {k: v.float() for k, v in ck["params"].items()}
    al = torch.sigmoid(p["opacities"].reshape(-1))
    idx = torch.nonzero(al * 255 + 0.5 >= 1).reshape(-1)            # = gsm_walk2_export full-file set
    return ck, p, idx


def basis1(d):
    return torch.stack([torch.full_like(d[:, 0], C0), -C1 * d[:, 1], C1 * d[:, 2], -C1 * d[:, 0]], 1)


def contrib():
    import gpu_guard
    gpu_guard.cap_torch()
    from gsplat import rasterization_2dgs, spherical_harmonics
    t0 = time.time(); OUTD.mkdir(parents=True, exist_ok=True)
    ck, p, idx = load()
    dev = "cuda"
    m = p["means"][idx].to(dev); q = torch.nn.functional.normalize(p["quats"][idx], dim=-1).to(dev)
    sc = torch.exp(p["scales"][idx]).to(dev); op = torch.sigmoid(p["opacities"].reshape(-1)[idx]).to(dev)
    shs = torch.cat([p["sh0"], p["shN"]], 1)[idx].to(dev)            # (N,16,3)
    n = len(m); deg = ck["sh_degree"]
    cams = np.load(DUMP / "cams.npz"); T = cams["T"].astype(np.float64); W, H = [int(v) for v in cams["size"]]
    K = torch.tensor(cams["Kr"], dtype=torch.float32, device=dev)[None]
    smax = torch.zeros(n, device=dev); ssum = torch.zeros(n, device=dev); nv = torch.zeros(n, device=dev, dtype=torch.int32)
    A = torch.zeros(n, 4, 4, device=dev); B = torch.zeros(n, 4, 3, device=dev)
    ones = torch.ones(n, 3, device=dev)
    for i in range(len(T)):
        vm = torch.from_numpy(np.linalg.inv(T[i])).float().to(dev)[None]
        col = ones.clone().requires_grad_(True)
        r = rasterization_2dgs(m, q, sc, op, col[None], vm, K, W, H, sh_degree=None, render_mode="RGB", near_plane=0.02, far_plane=20.0)
        r[0][0, ..., 0].sum().backward()
        w = col.grad[:, 0].detach(); del r
        smax = torch.maximum(smax, w); ssum += w
        vis = w > 1e-3; nv += vis.int()
        vi = torch.nonzero(vis).reshape(-1)
        if len(vi):
          with torch.no_grad():
            cp = torch.tensor(T[i][:3, 3], dtype=torch.float32, device=dev)
            d = torch.nn.functional.normalize(m[vi] - cp, dim=-1)
            c = spherical_harmonics(deg, d, shs[vi])                    # (k,3) SH sum, no +0.5
            b = basis1(d); ww = w[vi][:, None, None]
            A[vi] += ww * b[:, :, None] * b[:, None, :]; B[vi] += ww * b[:, :, None] * c[:, None, :]
        if i % 50 == 0:
            print(time.strftime("%T"), "view", i, "/", len(T), "visible", int(vis.sum()), round(time.time() - t0, 1), "s", flush=True)
    tmp = OUTD / "contrib.part.npz"
    np.savez(tmp, idx=idx.numpy(), score_max=smax.cpu().numpy(), score_sum=ssum.cpu().numpy(), n_views=nv.cpu().numpy(),
             A=A.cpu().numpy(), B=B.cpu().numpy(), made=time.strftime("%F %T"), gaussians=str(GS), cams=str(DUMP / "cams.npz"),
             rule="blend weight per splat = d sum(render R) / d colour_R, colours 1, rasterization_2dgs RGB near .02 far 20, all 494 training cams")
    os.replace(tmp, OUTD / "contrib.npz")
    print("contrib done", n, "splats", "zero-score", int((smax == 0).sum()), round(time.time() - t0, 1), "s", flush=True)


def path_dist(mean):
    D = json.load(open(SITE / "walk/walk_data.json")); G = D["grid"]; caps = D["captures"]
    nx, nz, cell, x0, z0 = G["nx"], G["nz"], G["cell"], G["x0"], G["z0"]
    xs = x0 + (np.arange(nx) + 0.5) * cell; zs = z0 + (np.arange(nz) + 0.5) * cell
    X, Z = np.meshgrid(xs, zs); d = np.full(X.shape, 1e9)
    for k in range(len(caps) - 1):                                   # same loop as walk2.html pathDist
        a, b = caps[k]["pos"], caps[k + 1]["pos"]; ux, uz = b[0] - a[0], b[2] - a[2]; L = ux * ux + uz * uz
        t = np.clip(((X - a[0]) * ux + (Z - a[2]) * uz) / L, 0, 1) if L > 0 else np.zeros_like(X)
        d = np.minimum(d, np.hypot(X - a[0] - t * ux, Z - a[2] - t * uz))
    d = d.reshape(-1)
    ix = np.floor((mean[:, 0] - x0) / cell).astype(np.int64); iz = np.floor((mean[:, 2] - z0) / cell).astype(np.int64)
    ok = (ix >= 0) & (iz >= 0) & (ix < nx) & (iz < nz)
    out = np.full(len(mean), 99.0); out[ok] = d[iz[ok] * nx + ix[ok]]
    return out


def build(name):
    import gsm_walk2_export as E
    t0 = time.time(); OUTD.mkdir(parents=True, exist_ok=True)
    N, rule, shm, drop, grid = opt("n", 800000), opt("rule", "contrib"), opt("sh", "refit"), opt("drop", 4.0), opt("grid", 0.0)
    ck, p, idx = load(); idx = idx.numpy()
    P = {k: v.numpy() for k, v in p.items()}
    mean, sh0, shN = P["means"][idx], P["sh0"][idx, 0, :], P["shN"][idx]
    op, ls, qt = P["opacities"].reshape(-1)[idx], P["scales"][idx], P["quats"][idx]
    al = 1 / (1 + np.exp(-op)); n = len(idx)
    info = dict(made=time.strftime("%F %T"), name=name, n_target=N, rule=rule, sh=shm, drop_m=drop, grid_m=grid, gaussians=str(GS), n_full=n)
    cand = np.ones(n, bool)
    if drop > 0:
        pd = path_dist(mean); cand &= pd < drop; info["dropped_path"] = int((~cand).sum())
    C = None
    if rule == "old":
        es = np.exp(ls); s2 = np.sort(es, 1)[:, 1:]; score = al * s2[:, 0] * s2[:, 1]
    else:
        C = np.load(OUTD / "contrib.npz"); assert (C["idx"] == idx).all(); score = C["score_max"].astype(np.float64)
        info["contrib_made"] = str(C["made"]); info["dropped_zero"] = int((cand & (score <= 0)).sum()); cand &= score > 0
    ci = np.nonzero(cand)[0]
    first = np.zeros(0, np.int64)
    if grid > 0:                                                    # coverage guard: best splat of every grid cell first
        g = np.floor(mean[ci] / grid).astype(np.int64); g -= g.min(0)
        key = (g[:, 0] * (g[:, 1].max() + 1) + g[:, 1]) * (g[:, 2].max() + 1) + g[:, 2]
        o = np.lexsort((-score[ci], key)); ks = key[o]; head = np.r_[True, ks[1:] != ks[:-1]]
        first = ci[o[head]]; info["grid_cells"] = int(len(first))
    rest = np.setdiff1d(ci, first, assume_unique=True); rest = rest[np.argsort(-score[rest])]
    sel = np.r_[first[np.argsort(-score[first])], rest][:N] if len(first) < N else first[np.argsort(-score[first])][:N]
    sel = np.sort(sel); info["n"] = int(len(sel)); info["n_candidates"] = int(len(ci))
    deg = int(shm) if shm in ("1", "2", "3") else 1                  # 11-30: sh 1/2/3 = keep that degree (plain truncation of higher bands)
    s0, sN = sh0[sel].copy(), shN[sel].copy()
    if shm == "refit":
        if C is None:
            C = np.load(OUTD / "contrib.npz"); assert (C["idx"] == idx).all()
        A = C["A"][sel].astype(np.float64); Bm = C["B"][sel].astype(np.float64)
        tr = np.trace(A, axis1=1, axis2=2); has = tr > 1e-8
        A[has] += (1e-4 * tr[has])[:, None, None] * np.eye(4)
        x = np.linalg.solve(A[has], Bm[has])                            # (k,4,3)
        s0[has] = x[:, 0, :]; sN[has, :3, :] = x[:, 1:4, :]
        info["refit"] = int(has.sum()); info["refit_none"] = int((~has).sum())
        info["refit_dc_change_mean_abs"] = float(np.abs(x[:, 0, :] - sh0[sel][has]).mean())
    raw, by = E.write_spz(SITE / f"walk2/phone_{name}.spz", mean[sel], s0, sN, op[sel], ls[sel], qt[sel], deg)
    info.update(file=f"walk2/phone_{name}.spz", raw_bytes=raw, bytes=by, sh_degree=deg, runtime_s=round(time.time() - t0, 1))
    tmp = OUTD / f"{name}.json.part"; tmp.write_text(json.dumps(info, indent=1)); os.replace(tmp, OUTD / f"{name}.json")
    print(json.dumps(info), flush=True)


if __name__ == "__main__":
    torch.set_num_threads(8)
    if sys.argv[1] == "contrib": contrib()
    elif sys.argv[1] == "build": build(sys.argv[2])

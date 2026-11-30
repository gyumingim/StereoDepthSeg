#!/usr/bin/env python3
"""realism_20261129 c15 - N1 floater ruler "opacity mass off the FFS mesh" (gate: runs/realism_20261129/c15/GATE.md). CPU only.

For every map (gaussians.pt): Gaussians whose centre lies inside the ruler_v2/ffs_mesh.ply bounding box grown by 10 cm ("box").
  w_area = opacity x surfel area (2DGS: s0 * s1 of the two surfel axes; 3DGS: product of the two largest scales), w_op = opacity.
  d = unsigned distance centre -> FFS mesh (open3d RaycastingScene.compute_distance).
  fm5      = sum(w_area | box & d > 5 cm) / sum(w_area | box)          (primary)
  fm5_op   = the same with w_op                                          (record)
  fm10     = sum(w_area | box & d > 10 cm) / sum(w_area | box)         (record)
Known-bad map: the map named base_s0 + 2 % of its Gaussians copied and moved 10-30 cm in a uniformly random direction
  (numpy default_rng(0)), written to OUT/bad_floaters.pt and measured as "bad".
Gate (record metric only, never a gate): adopt if SD(base_s0..s4, ddof 1) <= (bad - base_s0) / 3 AND c08 <= base_s0; otherwise drop.
Known limit: FFS-empty areas (white walls without FFS depth) also count as off-mesh (same bias as G3 floater).
  python r_c15_mass.py OUTDIR [--sub N] name=path/gaussians.pt [...]      (--sub N: random N Gaussians per map, test only)
"""
import json, os, sys, time
from pathlib import Path

import numpy as np

HERE = Path(__file__).resolve().parent
RV = HERE.parent / "runs/realism_20261129/ruler_v2"
SEEDS = ["base_s0", "base_s1", "base_s2", "base_s3", "base_s4"]


def now():
    return time.strftime("%F %T")


def load_params(p, sub=0):
    import torch
    ck = torch.load(p, map_location="cpu", weights_only=False)
    surfel = bool(ck.get("args", {}).get("surfel", 0))
    pr = {k: v.detach().cpu() for k, v in ck["params"].items()}
    if sub and len(pr["means"]) > sub:
        idx = torch.from_numpy(np.sort(np.random.default_rng(0).choice(len(pr["means"]), sub, replace=False)))
        pr = {k: v[idx] for k, v in pr.items()}
    return ck, pr, surfel


def weights(pr, surfel):
    import torch
    s = torch.exp(pr["scales"].float())
    area = (s[:, 0] * s[:, 1]) if surfel else torch.sort(s, 1, descending=True).values[:, :2].prod(1)
    op = torch.sigmoid(pr["opacities"].float()).reshape(-1)
    return pr["means"].float().numpy().astype(np.float64), (op * area).numpy().astype(np.float64), op.numpy().astype(np.float64)


def measure(sc, lo, hi, M, wa, wo, chunk=500000):
    import open3d as o3d
    box = np.all((M >= lo) & (M <= hi), 1); Mb = M[box]; d = np.empty(len(Mb))
    for i in range(0, len(Mb), chunk):
        d[i:i + chunk] = sc.compute_distance(o3d.core.Tensor(Mb[i:i + chunk].astype(np.float32)), nthreads=8).numpy()
    wa_b, wo_b = wa[box], wo[box]; A, O = max(wa_b.sum(), 1e-30), max(wo_b.sum(), 1e-30)
    return dict(fm5=float(wa_b[d > 0.05].sum() / A), fm5_op=float(wo_b[d > 0.05].sum() / O), fm10=float(wa_b[d > 0.10].sum() / A),
                n=int(len(M)), n_box=int(box.sum()), share_off5=float((d > 0.05).mean()) if len(d) else None,
                d_pct=dict(zip(["p50", "p90", "p99"], np.percentile(d, [50, 90, 99]).tolist())) if len(d) else None), d


def make_bad(ck, pr, out, sub):
    import torch
    rng = np.random.default_rng(0); n = len(pr["means"]); k = int(round(0.02 * n))
    idx = np.sort(rng.choice(n, k, replace=False)); v = rng.normal(size=(k, 3)); v /= np.linalg.norm(v, axis=1, keepdims=True)
    mv = v * rng.uniform(0.10, 0.30, size=(k, 1)); it = torch.from_numpy(idx)
    cp = {kk: vv[it].clone() for kk, vv in pr.items()}; cp["means"] = cp["means"] + torch.from_numpy(mv).to(cp["means"].dtype)
    bad = {kk: torch.cat([pr[kk], cp[kk]], 0) for kk in pr}
    info = dict(src_n=n, n_added=k, seed=0, move_m=[0.10, 0.30], direction="uniform on sphere (normalised normal draws)")
    if not sub:   # full map only (a subset file would be useless): the gate asks for c15/bad_floaters.pt
        ck2 = dict(ck); ck2["params"] = bad; ck2["c15_bad"] = info; torch.save(ck2, out / "bad_floaters.pt")
    return bad, info


def main():
    import open3d as o3d
    args = sys.argv[1:]; out = Path(args.pop(0)); sub = 0
    if args and args[0] == "--sub":
        args.pop(0); sub = int(args.pop(0))
    maps = dict(s.split("=", 1) for s in args); out.mkdir(parents=True, exist_ok=True); t0 = time.time()
    mesh = o3d.io.read_triangle_mesh(str(RV / "ffs_mesh.ply")); Vm = np.asarray(mesh.vertices); Fm = np.asarray(mesh.triangles)
    lo, hi = Vm.min(0) - 0.10, Vm.max(0) + 0.10
    sc = o3d.t.geometry.RaycastingScene(nthreads=8); sc.add_triangles(o3d.core.Tensor(Vm.astype(np.float32)), o3d.core.Tensor(Fm.astype(np.uint32)))
    res, hist, bad_info = {}, {}, None
    bins = np.r_[0, np.geomspace(0.005, 2.0, 40), np.inf]
    for nm, p in maps.items():
        ck, pr, surfel = load_params(p, sub); M, wa, wo = weights(pr, surfel)
        r, d = measure(sc, lo, hi, M, wa, wo); r.update(map=p, surfel=surfel); res[nm] = r; hist[nm] = np.histogram(d, bins)[0]
        print(nm, {k: r[k] for k in ("fm5", "fm5_op", "fm10", "n", "n_box")}, flush=True)
        if nm == "base_s0":
            bad, bad_info = make_bad(ck, pr, out, sub); M, wa, wo = weights(bad, surfel)
            r, d = measure(sc, lo, hi, M, wa, wo); r.update(map=str(out / "bad_floaters.pt") if not sub else "(in memory, --sub)", surfel=surfel)
            res["bad"] = r; hist["bad"] = np.histogram(d, bins)[0]; print("bad", {k: r[k] for k in ("fm5", "fm5_op", "fm10", "n", "n_box")}, flush=True)
            del bad
        del ck, pr
    verdict = {}
    have = [s for s in SEEDS if s in res]
    for key in ("fm5", "fm5_op", "fm10"):
        v = dict(seeds={s: res[s][key] for s in have})
        if len(have) >= 2:
            v["sd5_ddof1"] = float(np.std([res[s][key] for s in have], ddof=1)); v["n_seeds"] = len(have)
        if "bad" in res and "base_s0" in res:
            v["bad_minus_s0"] = res["bad"][key] - res["base_s0"][key]
            if "sd5_ddof1" in v:
                v["sd_ok"] = bool(v["sd5_ddof1"] <= v["bad_minus_s0"] / 3)
        for m in ("c08", "c14x0"):
            if m in res and "base_s0" in res:
                v[f"{m}_minus_s0"] = res[m][key] - res["base_s0"][key]
        if "c08" in res and "base_s0" in res:
            v["c08_ok"] = bool(res["c08"][key] <= res["base_s0"][key])
        if "sd_ok" in v and "c08_ok" in v and len(have) == 5:   # the gate needs all 5 seeds
            v["adopt"] = bool(v["sd_ok"] and v["c08_ok"])
        verdict[key] = v
    o = dict(made=now(), script=__file__, rules=__doc__, gate="runs/realism_20261129/c15/GATE.md", inputs=dict(maps=maps, mesh=str(RV / "ffs_mesh.ply")),
             sub=sub, box_lo=lo.tolist(), box_hi=hi.tolist(), bad=bad_info, maps=res, verdict=verdict,
             decision=("ADOPT N1 (record next to G3)" if verdict.get("fm5", {}).get("adopt") else
                       ("DROP N1" if "adopt" in verdict.get("fm5", {}) else "incomplete (missing seeds / c08 / bad)")),
             hist_bins_m=bins[:-1].tolist(), hist={k: v.tolist() for k, v in hist.items()}, runtime_s=round(time.time() - t0, 1))
    (out / "mass.json").write_text(json.dumps(o, indent=1)); print(json.dumps(dict(verdict=verdict, decision=o["decision"]), indent=1))
    try:   # picture: fm5 per map + bad
        import matplotlib
        matplotlib.use("Agg"); import matplotlib.pyplot as plt
        names = list(res); fig, ax = plt.subplots(1, 2, figsize=(11, 4))
        ax[0].bar(names, [res[n]["fm5"] for n in names], color=["#888" if n.startswith("base") else "#c33" if n == "bad" else "#36c" for n in names])
        ax[0].set_title("fm5 (opacity x area off mesh > 5 cm, share)"); ax[0].tick_params(axis="x", rotation=45)
        for n in names:
            ax[1].plot(bins[1:-1], np.cumsum(hist[n])[:-1] / max(hist[n].sum(), 1), label=n)
        ax[1].set_xscale("log"); ax[1].set_xlabel("distance to FFS mesh (m)"); ax[1].set_ylabel("share of box Gaussians <= d"); ax[1].legend(fontsize=7)
        fig.tight_layout(); fig.savefig(out / "mass.png", dpi=110)
    except Exception as e:   # noqa: BLE001
        print("plot skipped", e)


if __name__ == "__main__":
    os.environ.setdefault("OMP_NUM_THREADS", "8")
    main()

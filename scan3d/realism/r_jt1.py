#!/usr/bin/env python3
"""ORCH v6 twin judge for gate T1 (runs/realism_20261129/GATE_T1.md). Numbers + per-term words only; eye veto / GV are outside.
usage: r_jt1.py CAND V2DIR HELDOUT OUTJSON   e.g. r_jt1.py c05c v2/c05c c05cnl0/heldout.json c05cnl0/verdict_c05c.json
Arms CAND_s0, CAND_s1 vs twin_s0, twin_s1. Noise: v2/base/g2_noise.json (frozen, pooled), base seeds (G3), g1_seeds.json (G1)."""
import json, sys
from pathlib import Path
import numpy as np
R = Path(__file__).resolve().parent.parent / "runs/realism_20261129"
cand, v2, ho, outp = sys.argv[1], R / sys.argv[2], R / sys.argv[3], R / sys.argv[4]
L = lambda p: json.loads(Path(p).read_text())  # noqa: E731
NZ = L(R / "v2/base/g2_noise.json")["sd"]
seeds = [L(R / f"v2/base/base_s{i}.json") for i in range(5)]
G3M = ("hole", "floater", "needle", "behind")
sd3 = {m: float(np.std([s[m] for s in seeds], ddof=1)) for m in G3M}
g1s = L(R / "v2/base/g1_seeds.json")["table"]; sd1 = {m: float(np.std([g1s[k][m] for k in g1s if k.startswith("base_s")], ddof=1)) for m in ("lpips", "psnr")}
H = L(ho)["table"]; arms = {}
for i in (0, 1):
    a, t = f"{cand}_s{i}", f"twin_s{i}"
    c, b = L(v2 / f"{a}_g2.json")["open"], L(R / f"v2/base/{t}_g2.json")["open"]
    gc, gb = L(v2 / f"{a}.json"), L(R / f"v2/c14t/{t}.json")
    arms[a] = dict(g2_lpips=c["lpips"] - b["lpips"], g2_psnr_al=c["psnr_al"] - b["psnr_al"], g2_psnr_raw=c["psnr"] - b["psnr"],
                   chunks={k: c["chunks_mean"][k]["lpips"] - b["chunks_mean"][k]["lpips"] for k in b["chunks_mean"]},
                   g3={m: gc[m] - gb[m] for m in G3M}, g1={m: H[a][m] - H[t][m] for m in ("lpips", "psnr")},
                   n_gauss=gc.get("info", {}).get("n_gauss"))
A = list(arms.values()); mean = lambda f: float(np.mean([f(x) for x in A]))  # noqa: E731
dl = mean(lambda x: x["g2_lpips"]); primary = dl < -3 * NZ["lpips"] and all(x["g2_lpips"] < 0 for x in A)
guards = {"g2_psnr_al": (mean(lambda x: x["g2_psnr_al"]), -3 * NZ["psnr_al"], "low")}
for m in G3M:
    guards["g3_" + m] = (mean(lambda x: x["g3"][m]), 3 * sd3[m], "high")
guards["g1_lpips"] = (mean(lambda x: x["g1"]["lpips"]), 3 * sd1["lpips"], "high"); guards["g1_psnr"] = (mean(lambda x: x["g1"]["psnr"]), -3 * sd1["psnr"], "low")
gv = {k: dict(mean_diff=v, limit=lim, worse=bool(v < lim if side == "low" else v > lim)) for k, (v, lim, side) in guards.items()}
look = [k for k in A[0]["chunks"] if all(x["chunks"][k] > 3 * NZ[f"chunk{k}_lpips"] for x in A)]
out = dict(cand=cand, rule="GATE_T1.md", noise=dict(g2=NZ, g3=sd3, g1=sd1), arms=arms, primary=dict(mean_d_lpips=dl, limit=-3 * NZ["lpips"], better=bool(primary)),
           guards=gv, chunks_need_look=look, pass_by_numbers=bool(primary and not any(g["worse"] for g in gv.values())))
outp.write_text(json.dumps(out, indent=1))
print(f"{cand} T1: primary mean d_lpips {dl:+.4f} (limit {-3 * NZ['lpips']:+.4f}) -> {'better' if primary else 'not better'}")
for a, x in arms.items():
    print(f"  {a}: g2 lpips {x['g2_lpips']:+.4f} psnr_al {x['g2_psnr_al']:+.3f} | chunks " + " ".join(f"{k}:{v:+.4f}" for k, v in x["chunks"].items()))
for k, g in gv.items():
    print(f"  guard {k:12s} mean {g['mean_diff']:+.5f} limit {g['limit']:+.5f} {'WORSE' if g['worse'] else 'ok'}")
print("  chunks needing a look:", look or "none"); print("PASS by numbers" if out["pass_by_numbers"] else "NOT PASS by numbers")

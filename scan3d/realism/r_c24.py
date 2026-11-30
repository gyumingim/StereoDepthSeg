#!/usr/bin/env python3
"""c24 judge (gate runs/realism_20261129/c24/GATE.md): 10k-step screen vs known 30k results. usage: r_c24.py"""
import json
from pathlib import Path
import numpy as np
R = Path(__file__).resolve().parent.parent / "runs/realism_20261129"; V = R / "v2/c24"
L = lambda p: json.loads(Path(p).read_text())  # noqa: E731
G = {"twin": "k10t", "c05bnl": "k10b", "c27": "k10e", "c05c": "k10c", "c20": "k10m"}
K30 = {"c05bnl": -0.0151, "c27": 0.0055, "c05c": -0.0005, "c20": -0.0011}
g2 = {n: [L(V / f"{p}_s{i}_g2.json")["open"] for i in (0, 1)] for n, p in G.items()}
lp = {n: [x["lpips"] for x in v] for n, v in g2.items()}
sd10 = float(np.sqrt(np.mean([np.var(v, ddof=1) for v in lp.values()])))
res = {}
for n in K30:
    arms = [lp[n][i] - lp["twin"][i] for i in (0, 1)]; m = float(np.mean(arms))
    ch = {k: [g2[n][i]["chunks_mean"][k]["lpips"] - g2["twin"][i]["chunks_mean"][k]["lpips"] for i in (0, 1)] for k in g2["twin"][0]["chunks_mean"]}
    res[n] = dict(arms=arms, mean=m, k30=K30[n], advance=bool(m < -2 * sd10 and all(a < 0 for a in arms)), chunks=ch)
fl = [L(V / f"k10m_s{i}.json")["floater"] - L(V / f"k10t_s{i}.json")["floater"] for i in (0, 1)]
S = dict(S1=bool(res["c05bnl"]["advance"] and res["c05bnl"]["mean"] <= -0.0075),
         S2=bool((not res["c27"]["advance"]) and all(a > 0 for a in res["c27"]["arms"])),
         S3=bool((not res["c05c"]["advance"]) and (not res["c20"]["advance"])),
         S4=bool(all(f > 0.010 for f in fl)), S5=bool(sd10 <= 0.0030))
from scipy.stats import spearmanr
rho = float(spearmanr([res[n]["mean"] for n in K30], [K30[n] for n in K30])[0])
out = dict(sd10=sd10, twin_lpips=lp["twin"], res=res, c20_floater_arms=fl, gates=S, spearman=rho, adopted=bool(all(S.values())))
(R / "c24/verdict_c24.json").write_text(json.dumps(out, indent=1))
print(json.dumps({k: out[k] for k in ("sd10", "gates", "spearman", "adopted")}), flush=True)
for n, r in res.items():
    print(f"  {n}: 10k arms {r['arms'][0]:+.4f} {r['arms'][1]:+.4f} mean {r['mean']:+.4f} (30k {r['k30']:+.4f}) advance {r['advance']}")
print("  c20 floater arms", fl)

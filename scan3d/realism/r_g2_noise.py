#!/usr/bin/env python3
"""ORCH v6: freeze the G2 noise for gate T1 (GATE_T1.md). Pooled within-group sample SD over same-method twin seed groups.
usage: r_g2_noise.py   -> writes runs/realism_20261129/v2/base/g2_noise.json (refuses to overwrite)."""
import json, sys, time
from pathlib import Path
import numpy as np
R = Path(__file__).resolve().parent.parent / "runs/realism_20261129"; out = R / "v2/base/g2_noise.json"
if out.exists():
    sys.exit("g2_noise.json exists (frozen) - not overwritten")
G = {"twin": [R / f"v2/base/twin_s{i}_g2.json" for i in range(3)], "c05bt": [R / f"v2/c05bt/c05bt_s{i}_g2.json" for i in range(2)],
     "c05bnl": [R / f"v2/c05bnl/c05bnl_s{i}_g2.json" for i in range(2)], "c14t": [R / f"v2/c14t/c14t_s{i}_g2.json" for i in range(2)],
     "c20t": [R / f"v2/c20/c20t_s{i}_g2.json" for i in range(2)]}
used, ss, df = {}, {}, 0
for g, fs in G.items():
    fs = [f for f in fs if f.exists()]
    if len(fs) < 2:
        continue
    O = [json.loads(f.read_text())["open"] for f in fs]; used[g] = [str(f.relative_to(R)) for f in fs]; df += len(fs) - 1
    vals = {"lpips": [o["lpips"] for o in O], "psnr_al": [o["psnr_al"] for o in O]}
    for k in O[0]["chunks_mean"]:
        vals[f"chunk{k}_lpips"] = [o["chunks_mean"][k]["lpips"] for o in O]
    for m, v in vals.items():
        ss[m] = ss.get(m, 0.0) + float(np.sum((np.array(v) - np.mean(v)) ** 2))
sd = {m: (s / df) ** 0.5 for m, s in ss.items()}
out.write_text(json.dumps(dict(made=time.strftime("%F %T"), groups=used, dof=df, sd=sd, rule="pooled within-group sample SD; gate T1 uses 3 x sd"), indent=1))
print(json.dumps(dict(dof=df, groups={g: len(v) for g, v in used.items()}, sd={m: round(v, 5) for m, v in sd.items()})))

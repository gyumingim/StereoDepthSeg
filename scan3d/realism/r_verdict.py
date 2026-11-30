#!/usr/bin/env python3
"""realism RULER v2 verdict (11-30). usage: r_verdict.py CYCLE NAME [--ref REF] [--g1 path/heldout.json] [--v2dir v2/CYCLE]
Noise: sample SD (ddof 1) over the baseline seeds base_s0..s4 (v2/base/base_sN.json for G3/G4/R5/R6, v2/base/g1_seeds.json for G1).
better / worse = |diff| > 3 x SD (direction per metric); else same. Promotion (RULER_v2): (G3 better) AND G1 lpips and psnr not worse.
(G2 is judged separately for on-path candidates.) Reference REF default base_s0 (looked up in v2/base or the cycle's v2 dir).
Writes CYCLE/verdict_NAME[_vs_REF].json and prints one compact table. Eye veto / seed-1 repeat are outside this script."""
import json, sys, time
from pathlib import Path
import numpy as np
R = Path(__file__).resolve().parent.parent / "runs/realism_20261129"
cyc, name = sys.argv[1], sys.argv[2]; arg = lambda k, d=None: sys.argv[sys.argv.index(k) + 1] if k in sys.argv else d  # noqa: E731
ref = arg("--ref", "base_s0"); v2d = R / arg("--v2dir", f"v2/{cyc}"); g1p = Path(arg("--g1", str(R / cyc / "heldout.json")))
LOW = ["g3", "hole", "floater", "needle", "behind", "g4_kid", "r5_warp_err", "r5_lum_jump"]; GATE3 = ["g3"]
seeds = [json.loads((R / f"v2/base/base_s{i}.json").read_text()) for i in range(5) if (R / f"v2/base/base_s{i}.json").exists()]
g1s = json.loads((R / "v2/base/g1_seeds.json").read_text())["table"]
def load(nm):
    for d in (v2d, R / "v2/base"):
        if (d / f"{nm}.json").exists():
            return json.loads((d / f"{nm}.json").read_text())
    raise SystemExit(f"no v2 json for {nm}")
c, r = load(name), load(ref)
g1c = json.loads(g1p.read_text())["table"]
g1r = g1c.get(ref) or g1s.get(ref)
rows, out = [], dict(made=time.strftime("%F %T"), cycle=cyc, name=name, ref=ref, n_seeds=len(seeds), rule="|diff| > 3 x seed SD (ddof 1)")
def judge(m, dv, sd, low):
    if sd is None or not np.isfinite(sd):
        return "n/a"
    if abs(dv) <= 3 * sd:
        return "same"
    return "better" if (dv < 0) == low else "worse"
for m in LOW + ["r6_grad_ratio", "ply_mb"]:
    if m not in c or m not in r or c[m] is None:
        continue
    vals = [s[m] for s in seeds if m in s and s[m] is not None]; sd = float(np.std(vals, ddof=1)) if len(vals) >= 2 else None
    dv = float(c[m] - r[m]); v = judge(m, dv, sd, m in LOW) if m not in ("r6_grad_ratio", "ply_mb") else "record"
    rows.append((m, r[m], c[m], dv, sd, v))
for m, low in (("lpips", True), ("psnr", False)):
    vals = [g1s[k][m] for k in g1s if k.startswith("base_s")]; sd = float(np.std(vals, ddof=1)) if len(vals) >= 2 else None
    dv = float(g1c[name][m] - g1r[m]); rows.append(("G1_" + m, g1r[m], g1c[name][m], dv, sd, judge(m, dv, sd, low)))
V = {x[0]: x[5] for x in rows}
promote = V.get("g3") == "better" and V.get("G1_lpips") != "worse" and V.get("G1_psnr") != "worse"
out["rows"] = [dict(metric=m, ref=a, cand=b, diff=d, seed_sd=s, verdict=v) for m, a, b, d, s, v in rows]
out["promote_by_numbers"] = bool(promote); out["note"] = "numbers only; eye veto + seed-1 repeat still required before a promotion"
fn = R / cyc / (f"verdict_{name}.json" if ref == "base_s0" else f"verdict_{name}_vs_{ref}.json"); fn.parent.mkdir(parents=True, exist_ok=True)
fn.write_text(json.dumps(out, indent=1))
print(f"{cyc} {name} vs {ref} (seeds {len(seeds)})  promote_by_numbers={promote}")
for m, a, b, d, s, v in rows:
    print(f"  {m:14s} ref {a:.5g}  cand {b:.5g}  diff {d:+.4g}  sd {s if s is None else round(s, 6)}  {v}")

#!/usr/bin/env python3
"""c05pc (EXPLORATORY): side-by-side c05b3rnl vs c05m2nl vs c05pcnl from the r_jt2 verdicts (GATE.md 'Comparison against c05b3rnl';
copy of c05m2/table.py + c05m2nl column + fill shares from the fused meta). Writes c05pc/compare.json."""
import json, time
from pathlib import Path
R = Path(__file__).resolve().parents[1]
V = {"c05b3rnl": (R / "c05b3rnl0/verdict_c05b3rnl.json", "fused_moge3brnl3", "fused_moge3br_vitg"),
     "c05m2nl": (R / "c05m2nl0/verdict_c05m2nl.json", "fused_mapany2nl", "fused_mapany2"),
     "c05pcnl": (R / "c05pcnl0/verdict_c05pcnl.json", "fused_pdanl", "fused_pda")}


def row(v):
    arms = v["arms"]; ks = sorted(arms)
    m = lambda f: sum(f(arms[k]) for k in ks) / len(ks)
    return dict(arms={k: dict(all10_dlpips=arms[k]["g2_lpips"], psnr_al=arms[k]["g2_psnr_al"], chunks=arms[k]["chunks"]) for k in ks},
                mean_dlpips=v["primary"]["mean_d_lpips"], limit=v["primary"]["limit"], primary_better=v["primary"]["better"],
                D_new=v["replication_new"]["D_new"], D_new_verdict=v["replication_new"]["verdict"],
                psnr_al=m(lambda x: x["g2_psnr_al"]), g1_lpips=m(lambda x: x["g1"]["lpips"]), g1_psnr=m(lambda x: x["g1"]["psnr"]),
                floater=m(lambda x: x["g3"]["floater"]), behind=m(lambda x: x["g3"]["behind"]), hole=m(lambda x: x["g3"]["hole"]),
                needle=m(lambda x: x["g3"]["needle"]), chunks_better_both=v["readings"]["c_chunks_better_both_arms"] if "readings" in v else None,
                pass_by_numbers=v["pass_by_numbers"], guards_failed=v["guards_failed"], guards=v["guards"])


rows = {}
for n, (f, fnl, ffull) in V.items():
    r = row(json.load(open(f)))
    r["fill_share_nl"] = json.load(open(R / "inputs" / fnl / "meta.json"))["fill_share"]
    mf = json.load(open(R / "inputs" / ffull / "meta.json")); r["fill_share_full"] = mf["fill_share"]
    r["violation_holdout_pm3pm9_full"] = mf.get("violation", {}).get("c05b", {}).get("holdout_offsets_pm3pm9_5cm5pct", {}).get("fill")
    rows[n] = r
A = json.load(open(V["c05b3rnl"][0])); sd = A["noise"]["g2_sd"]["lpips"]
a, b = rows["c05b3rnl"], rows["c05pcnl"]
diff = b["mean_dlpips"] - a["mean_dlpips"]
gworse = [k for k in a["guards"] if (b["guards"][k]["mean_diff"] - a["guards"][k]["mean_diff"]) * (1 if a["guards"][k]["limit"] > 0 else -1) > abs(a["guards"][k]["limit"])]
better = diff < -sd and not gworse
c = rows["c05m2nl"]; diff_m2 = b["mean_dlpips"] - c["mean_dlpips"]
out = dict(made=time.strftime("%F %T"), label="EXPLORATORY (탐색용)", rows=rows, mean_dlpips_diff_vs_c05b3rnl=diff, mean_dlpips_diff_vs_c05m2nl=diff_m2, sd=sd,
           guards_worse_than_c05b3rnl_by_more_than_limit=gworse,
           verdict="c05pc better than c05b3r" if better else ("c05pc worse than c05b3r" if diff > sd else "no clear difference"))
(R / "c05pc/compare.json").write_text(json.dumps(out, indent=1))
for n, r in rows.items():
    print(n, " ".join(f"{k} {v['all10_dlpips']:+.4f}" for k, v in r["arms"].items()), f"mean {r['mean_dlpips']:+.4f} (lim {r['limit']:+.4f})",
          f"D_new {r['D_new']:+.4f} {r['D_new_verdict']}", f"psnr_al {r['psnr_al']:+.3f}", f"g1 lpips {r['g1_lpips']:+.4f} psnr {r['g1_psnr']:+.3f}",
          f"floater {r['floater']:+.4f} behind {r['behind']:+.4f} hole {r['hole']:+.4f} needle {r['needle']:+.4f}", "chunks_better", r["chunks_better_both"],
          f"fill nl {r['fill_share_nl']:.3f} full {r['fill_share_full']:.3f}", "pass", r["pass_by_numbers"], "failed", r["guards_failed"])
    print("   chunks", {k: v["chunks"] for k, v in r["arms"].items()})
print("diff vs c05b3rnl", round(diff, 4), "vs c05m2nl", round(diff_m2, 4), "sd", round(sd, 4), "gworse", gworse, "->", out["verdict"])

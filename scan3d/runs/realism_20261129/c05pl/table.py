#!/usr/bin/env python3
"""c05pl: side-by-side c05b3rnl vs c05plnl from the r_jt2 verdicts (GATE.md 'Comparison against c05b3rnl'; copy of c05pc/table.py with
the c05plnl column) + fill / replaced shares from the fused meta + optional c43 FFS-independent floater reading. Writes c05pl/compare.json."""
import json, time
from pathlib import Path
R = Path(__file__).resolve().parents[1]
V = {"c05b3rnl": (R / "c05b3rnl0/verdict_c05b3rnl.json", "fused_moge3brnl3", "fused_moge3br_vitg"),
     "c05plnl": (R / "c05plnl0/verdict_c05plnl.json", "fused_plnl", "fused_pl")}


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
    mn = json.load(open(R / "inputs" / fnl / "meta.json")); r["fill_share_nl"] = mn["fill_share"]; r["replaced_share_of_fill_nl"] = mn.get("replaced_share_of_F2")
    mf = json.load(open(R / "inputs" / ffull / "meta.json")); r["fill_share_full"] = mf["fill_share"]
    rows[n] = r
A = json.load(open(V["c05b3rnl"][0])); sd = A["noise"]["g2_sd"]["lpips"]
a, b = rows["c05b3rnl"], rows["c05plnl"]
diff = b["mean_dlpips"] - a["mean_dlpips"]
gworse = [k for k in a["guards"] if (b["guards"][k]["mean_diff"] - a["guards"][k]["mean_diff"]) * (1 if a["guards"][k]["limit"] > 0 else -1) > abs(a["guards"][k]["limit"])]
better = diff < -sd and not gworse
guard_line = {k: dict(c05b3rnl=a[k], c05plnl=b[k], diff=b[k] - a[k]) for k in ("floater", "behind", "hole", "needle")}
out = dict(made=time.strftime("%F %T"), rows=rows, mean_dlpips_diff_vs_c05b3rnl=diff, sd=sd, guard_change_vs_c05b3rnl=guard_line,
           guards_worse_than_c05b3rnl_by_more_than_limit=gworse,
           verdict="c05pl better than c05b3r" if better else ("c05pl worse than c05b3r" if diff > sd else "no clear difference"))
c43 = R / "c05pl/c43/parts"
if c43.exists():
    out["c43_reading"] = {p.stem: {k: v for k, v in json.load(open(p)).items() if k in ("F43", "T43", "hole43", "U43", "A43_contra", "A43_unseen")}
                          for p in sorted(c43.glob("*.json"))}
(R / "c05pl/compare.json").write_text(json.dumps(out, indent=1))
for n, r in rows.items():
    print(n, " ".join(f"{k} {v['all10_dlpips']:+.4f}" for k, v in r["arms"].items()), f"mean {r['mean_dlpips']:+.4f} (lim {r['limit']:+.4f})",
          f"D_new {r['D_new']:+.4f} {r['D_new_verdict']}", f"psnr_al {r['psnr_al']:+.3f}", f"g1 lpips {r['g1_lpips']:+.4f} psnr {r['g1_psnr']:+.3f}",
          f"floater {r['floater']:+.4f} behind {r['behind']:+.4f} hole {r['hole']:+.4f} needle {r['needle']:+.4f}", "chunks_better", r["chunks_better_both"],
          f"fill nl {r['fill_share_nl']:.3f} full {r['fill_share_full']:.3f}", "pass", r["pass_by_numbers"], "failed", r["guards_failed"])
    print("   chunks", {k: v["chunks"] for k, v in r["arms"].items()})
print("diff", round(diff, 4), "sd", round(sd, 4), "gworse", gworse, "->", out["verdict"]); print("GUARDS", json.dumps(guard_line))
if "c43_reading" in out:
    print("C43", json.dumps(out["c43_reading"]))

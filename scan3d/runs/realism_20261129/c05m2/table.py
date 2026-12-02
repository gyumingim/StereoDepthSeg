#!/usr/bin/env python3
"""c05m2: side-by-side c05b3rnl vs c05m2nl from the two r_jt2 verdicts (GATE.md 'Comparison against c05b3rnl'). Writes compare.json."""
import json, time
from pathlib import Path
R = Path(__file__).resolve().parents[1]
A = json.load(open(R / "c05b3rnl0/verdict_c05b3rnl.json")); B = json.load(open(R / "c05m2nl0/verdict_c05m2nl.json"))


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


a, b = row(A), row(B)
sd = A["noise"]["g2_sd"]["lpips"]
diff = b["mean_dlpips"] - a["mean_dlpips"]
gworse = [k for k in a["guards"] if (b["guards"][k]["mean_diff"] - a["guards"][k]["mean_diff"]) * (1 if a["guards"][k]["limit"] > 0 else -1) > abs(a["guards"][k]["limit"])]
better = diff < -sd and not gworse
out = dict(made=time.strftime("%F %T"), c05b3rnl=a, c05m2nl=b, mean_dlpips_diff=diff, sd=sd, guards_worse_than_c05b3rnl_by_more_than_limit=gworse,
           verdict="c05m2 better than c05b3r" if better else ("c05m2 worse than c05b3r" if diff > sd else "no clear difference"))
(R / "c05m2/compare.json").write_text(json.dumps(out, indent=1))
for n, r in (("c05b3rnl", a), ("c05m2nl", b)):
    print(n, " ".join(f"{k} {v['all10_dlpips']:+.4f}" for k, v in r["arms"].items()), f"mean {r['mean_dlpips']:+.4f} (lim {r['limit']:+.4f})",
          f"D_new {r['D_new']:+.4f} {r['D_new_verdict']}", f"psnr_al {r['psnr_al']:+.3f}", f"g1 lpips {r['g1_lpips']:+.4f} psnr {r['g1_psnr']:+.3f}",
          f"floater {r['floater']:+.4f} behind {r['behind']:+.4f}", "chunks_better", r["chunks_better_both"], "pass", r["pass_by_numbers"], "failed", r["guards_failed"])
print("diff", round(diff, 4), "sd", round(sd, 4), "gworse", gworse, "->", out["verdict"])

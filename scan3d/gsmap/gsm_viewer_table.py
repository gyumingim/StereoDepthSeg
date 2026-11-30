"""Summary of viewer/fps.jsonl (+ perf/<cycle>/metrics.json) per (cycle, name): fps mean / 1 % low per rep and their mean,
GL_RENDERER short name, vsync state. Read only.

  python gsm_viewer_table.py [--since=2026-11-30 10:05] [--metrics=V1,P0]
"""
import json, sys
from collections import OrderedDict
from pathlib import Path

HERE = Path(__file__).resolve().parent
RUN = HERE.parent / "runs/realism_20261129/viewer"
SITE = Path("/mnt/c/Users/a3162/scan3d_handoff/site")


def opt(name, d):
    for a in sys.argv:
        if a.startswith(f"--{name}="):
            return a.split("=", 1)[1]
    return d


since = opt("since", "2026-11-30 10:05")
rows = [json.loads(l) for l in open(RUN / "fps.jsonl", encoding="utf-8") if l.strip()]
g = OrderedDict()
for r in rows:
    if r["made"] < since:
        continue
    if r.get("timeout"):
        print("TIMEOUT", r["cycle"], r["name"], r["rep"], r.get("state"), r.get("errors")); continue
    g.setdefault((r["cycle"], r["name"]), []).append(r)
print(f"{'cycle':6} {'name':18} {'reps mean_fps':24} {'reps low1_fps':22} mean/low1   med_ms  canvas      gpu")
for (c, n), rs in g.items():
    mf = [r["mean_fps"] for r in rs]; lf = [r["low1_fps"] for r in rs]
    gl = "iGPU" if rs[0].get("igpu") else rs[0].get("gl", "?")[:30]
    print(f"{c:6} {n:18} {str(mf):24} {str(lf):22} {sum(mf)/len(mf):5.2f}/{sum(lf)/len(lf):5.2f} "
          f"{rs[0]['median_ms']:6} {str(rs[0]['canvas']):11} {gl} uncap={rs[0].get('uncap', 1)}")
for c in [x for x in opt("metrics", "").split(",") if x]:
    m = json.load(open(SITE / "view_compare/perf" / c / "metrics.json"))
    for va, s in m["summary"].items():
        if "vs_true_all" in s:
            print(c, f"{va:18}", "PSNR vs true all/on/off", s["vs_true_all"]["psnr"], s.get("vs_true_on", {}).get("psnr"),
                  s.get("vs_true_off", {}).get("psnr"), "LPIPS all", s["vs_true_all"]["lpips"])

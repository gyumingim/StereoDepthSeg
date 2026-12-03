"""Build site/sam3d/page_data.json for sam3d_boxes.html from run stats + export info + notes.

usage: python s3d_page_data.py <stats.json> <site_sam3d_dir> <notes.json> [stats_tex.json]
notes.json: {"conclusion": html, "how": [html...], "boxes": {"17": {"grade": .., "note": ..}}}
"""
import json, os, sys, time

stats, dst, notes = sys.argv[1:4]
S = json.load(open(stats)); T = {r["n"]: r for r in json.load(open(sys.argv[4]))["results"]} if len(sys.argv) > 4 else {}; E = json.load(open(os.path.join(dst, "export_info.json"))); N = json.load(open(notes))
order = [int(x) for x in N.get("order", [])] or [r["n"] for r in S["results"]]
R = {r["n"]: r for r in S["results"]}
boxes = []
for n in order:
    r = R[n]; e = E[f"box_{n:02d}"]
    ply = os.path.join(dst, f"box_{n:02d}.ply")
    boxes.append({"n": n, "kf": r["kf"], "j": r["j"], "total_s": r["total_s"],
                  "peak_alloc_mib": r["peak_stage_alloc_mib"], "smi_peak_mib": r["smi_poll_peak_mib"],
                  "n_gauss": r["n_gauss"], "faces_full": e["faces_full"],
                  "tex_s": T.get(n, {}).get("total_s"), "tex_peak_alloc_mib": T.get(n, {}).get("peak_stage_alloc_mib"),
                  "tex_smi_peak_mib": T.get(n, {}).get("smi_poll_peak_mib"), "tex_ok": T.get(n, {}).get("ok", False),
                  "faces_tex": e.get("faces_tex"), "tex_mb": e.get("tex_mb"), "vc_mb": e.get("vc_mb"),
                  "ply_mb": round(os.path.getsize(ply) / 1e6) if os.path.exists(ply) else 0,
                  **N["boxes"].get(str(n), {"grade": "-", "note": "-"})})
out = {"made": time.strftime("%Y-%m-%d %H:%M"), "stats_file": stats, "stats_tex_file": sys.argv[4] if len(sys.argv) > 4 else None, "load_s": S["load_s"],
       "smi_baseline_mib": S["smi_baseline_mib"], "conclusion": N["conclusion"], "how": N["how"], "boxes": boxes}
json.dump(out, open(os.path.join(dst, "page_data.json"), "w"), ensure_ascii=False, indent=1)
print("wrote", os.path.join(dst, "page_data.json"))

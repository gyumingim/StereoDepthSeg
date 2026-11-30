"""twin-judge (ORCH v5): python3 jtwin.py CAND V2DIR HELDOUT OUTJSON [min_chunks]  e.g. c20t runs/.../v2/c20 c20t0/heldout.json
G2 vs own twin (lpips < -3*0.00084, psnr_al > -3*0.047, >= min_chunks/6 lpips better), G3 terms (hole/floater/needle/g3) vs own twin by 3 x seed SD,
G1 (r_heldout) vs own twin by 3 x G1 seed SD. Prints and writes OUTJSON."""
import json, sys, numpy as np
from pathlib import Path
R = Path.home() / "scanner/StereoDepthSeg-gsmap/scan3d/runs/realism_20261129"
cand, v2, ho, outp = sys.argv[1], R / sys.argv[2], R / sys.argv[3], R / sys.argv[4]; mc = int(sys.argv[5]) if len(sys.argv) > 5 else 4
L = lambda p: json.loads(Path(p).read_text())
seeds = [L(R / f"v2/base/base_s{i}.json") for i in range(5)]
sd = {m: float(np.std([s[m] for s in seeds], ddof=1)) for m in ("g3", "hole", "floater", "needle", "behind")}
g1s = L(R / "v2/base/g1_seeds.json")["table"]; g1sd = {m: float(np.std([g1s[k][m] for k in g1s if k.startswith("base_s")], ddof=1)) for m in ("lpips", "psnr")}
H = L(ho)["table"]; out = {"arms": {}}; allp = True
for i in (0, 1):
    a, t = f"{cand}_s{i}", f"twin_s{i}"
    c, b = L(v2 / f"{a}_g2.json")["open"], L(R / f"v2/base/{t}_g2.json")["open"]
    dl, dp, dr = c["lpips"] - b["lpips"], c["psnr_al"] - b["psnr_al"], c["psnr"] - b["psnr"]
    nb = sum(c["chunks_mean"][k]["lpips"] < b["chunks_mean"][k]["lpips"] for k in b["chunks_mean"])
    gc = L(v2 / f"{a}.json"); gb = L(R / f"v2/c14t/{t}.json")
    g3 = {m: (gc[m] - gb[m], "worse" if gc[m] - gb[m] > 3 * sd[m] else ("better" if gc[m] - gb[m] < -3 * sd[m] else "same")) for m in sd}
    g1 = {m: H[a][m] - H[t][m] for m in ("lpips", "psnr")}
    g1v = {"lpips": "worse" if g1["lpips"] > 3 * g1sd["lpips"] else "ok", "psnr": "worse" if g1["psnr"] < -3 * g1sd["psnr"] else "ok"}
    ok = dl < -3 * 0.00084 and dp > -3 * 0.047 and nb >= mc and all(g3[m][1] != "worse" for m in ("g3", "hole", "floater", "needle")) and all(v == "ok" for v in g1v.values())
    allp &= ok
    out["arms"][a] = dict(d_lpips=dl, d_psnr_al=dp, d_psnr_raw=dr, chunks_lpips_better=f"{nb}/6", g3=g3, g1=g1, g1_verdict=g1v, n_gauss=gc.get("info", {}).get("n_gauss"), pass_=bool(ok))
    print(a, f"G2 lpips {dl:+.4f} psnr_al {dp:+.3f} raw {dr:+.3f} chunks {nb}/6 | G3", {m: f"{v[0]:+.4f} {v[1]}" for m, v in g3.items()}, "| G1", {m: round(v, 4) for m, v in g1.items()}, g1v, "->", "PASS" if ok else "no")
out["pass_by_numbers"] = bool(allp); print("PASS by numbers" if allp else "NOT PASS"); outp.write_text(json.dumps(out, indent=1))

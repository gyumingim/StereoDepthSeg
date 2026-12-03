#!/usr/bin/env python3
"""realism_20261129 SAM-as-ruler (2026-12-03, Fable note ideas/fable_sam_uses_20261203.md item 1). READ-ONLY reading, no training, no gate change.

Where are the G3 floater / behind pixels that make c05b3rnl (and c05plnl) fail the T2 guards? Same frozen ruler as the verdict:
r_v2.g3g4 on the 200 OPEN side poses of ruler_v2/side_poses.npz, reference = ruler_v2/mesh_depth.npz (FFS mesh), hit = (D > 0) & vm,
tol = max(5 cm, 5 % D); floater = al >= 0.5 & hit & ed < D - tol; behind = al >= 0.5 & hit & ed > D + tol; per pose / n_hit, mean over poses.
Base = mean of the 4 v3 baseline twins tw3_s0..s3 (r_jt2 n_base 4); candidate = mean of its 2 arms (same as the guard mean_diff).

  render OUT   (gsmap venv, GPU) RGB of tw3_s0 and c05b3rnl_s0 at the 200 open side poses -> OUT/rgb/<tag>/<k>.png (vm outside = black, as score)
  sam OUT      (sam3 venv, GPU) SAM 3.1 image mode, 12 prompts, score >= 0.5 -> OUT/sam/<tag>/<k>.npz (label map, instance map, masks)
               class map priority: person > objects (desk table box shelf cabinet chair monitor) > door > planar (floor wall ceiling) > unknown;
               within a priority level the higher score wins.
  count OUT    (gsmap venv, GPU) renders the 8 maps, reproduces per-map floater / behind (checked against the verdict jsons), splits them by
               class (labels from SAM on the tw3_s0 render = main; SAM on the c05b3rnl_s0 render and the c05pl 3D planes = checks),
               boundary band (6 px around instance-map boundaries whose FFS-mesh depth jumps > 5 % in a 7x7 window; counted separately),
               wall flatness (rendered depth inside SAM planar masks vs c05pl planes_full.json), example images -> OUT/stats.json, OUT/ex_*.jpg
"""
import json, os, sys, time
from pathlib import Path

import cv2
import numpy as np

HERE = Path(__file__).resolve().parent
S = HERE.parent
R = S / "runs/realism_20261129"
RV = R / "ruler_v2"
PROMPTS = ["floor", "wall", "ceiling", "door", "desk", "table", "box", "shelf", "cabinet", "chair", "monitor", "person"]
CODE = {p: i + 1 for i, p in enumerate(PROMPTS)}          # 0 = unknown
NAMES = ["unknown"] + PROMPTS
PLANAR = ("floor", "wall", "ceiling"); OBJ = ("desk", "table", "box", "shelf", "cabinet", "chair", "monitor")
RANK = {**{p: 1 for p in PLANAR}, "door": 2, **{p: 3 for p in OBJ}, "person": 4}
MAPS = {**{f"tw3_s{i}": R / f"tw3_s{i}/gs/gaussians.pt" for i in range(4)},
        "c05b3rnl_s0": R / "c05b3rnl0/gs/gaussians.pt", "c05b3rnl_s1": R / "c05b3rnl1/gs/gaussians.pt",
        "c05plnl_s0": R / "c05plnl0/gs/gaussians.pt", "c05plnl_s1": R / "c05plnl1/gs/gaussians.pt"}
VJSON = {**{f"tw3_s{i}": R / f"v3/tw3/tw3_s{i}.json" for i in range(4)},
         **{f"c05b3rnl_s{i}": R / f"v3/c05b3rnl/c05b3rnl_s{i}.json" for i in range(2)},
         **{f"c05plnl_s{i}": R / f"v3/c05plnl/c05plnl_s{i}.json" for i in range(2)}}
BASE = [f"tw3_s{i}" for i in range(4)]
CANDS = {"c05b3rnl": ["c05b3rnl_s0", "c05b3rnl_s1"], "c05plnl": ["c05plnl_s0", "c05plnl_s1"]}
LABEL_TAGS = {"tw3_s0": "base_render", "c05b3rnl_s0": "cand_render"}
BAND_PX, JUMP_REL = 6, 0.05


def now():
    return time.strftime("%F %T")


def ruler():
    sys.path.insert(0, str(S / "appear")); sys.path.insert(0, str(S / "gsmap")); sys.path.insert(0, str(S)); sys.path.insert(0, str(HERE))
    from common import cams, vmask
    sp = np.load(RV / "side_poses.npz"); sel = sp["open"]; K = sp["K"]
    kf, _, _, (W, H), c0 = cams(); vm = vmask(c0, W, H)
    return sp["T"][sel], K, vm, W, H, sel


def render(out):
    import r_v2
    out = Path(out); P, K, vm, W, H, _ = ruler(); r_v2.check_frozen()
    for nm in LABEL_TAGS:
        d = out / "rgb" / nm; d.mkdir(parents=True, exist_ok=True); mp = r_v2.Map(str(MAPS[nm]))
        for k, Tn in enumerate(P):
            rgb, _, _ = mp.render(np.linalg.inv(Tn), K, ed=False); im = (rgb.cpu().numpy() * vm[..., None] * 255).round().astype(np.uint8)
            cv2.imwrite(str(d / f"{k:03d}.png"), cv2.cvtColor(im, cv2.COLOR_RGB2BGR))
        print(now(), "rendered", nm, flush=True); del mp


def sam(out):
    os.environ.setdefault("HF_HUB_OFFLINE", "1"); os.environ.setdefault("TRANSFORMERS_OFFLINE", "1")
    import torch
    from PIL import Image
    from sam3.model_builder import build_sam3_image_model
    from sam3.model.sam3_image_processor import Sam3Processor
    out = Path(out); ck = Path.home() / "scanner/models_dc/sam3.1/sam3.1_multiplex.pt"
    model = build_sam3_image_model(checkpoint_path=str(ck), load_from_HF=False); proc = Sam3Processor(model, confidence_threshold=0.5)
    log = {}
    for nm in LABEL_TAGS:
        src = out / "rgb" / nm; dst = out / "sam" / nm; dst.mkdir(parents=True, exist_ok=True); t0 = time.time(); cnt = {}
        for f in sorted(src.glob("*.png")):
            if (dst / f"{f.stem}.npz").exists():
                continue
            bgr = cv2.imread(str(f)); H, W = bgr.shape[:2]; im = Image.fromarray(cv2.cvtColor(bgr, cv2.COLOR_BGR2RGB)); recs = []
            with torch.autocast("cuda", dtype=torch.bfloat16):
                st = proc.set_image(im)
                for p in PROMPTS:
                    o = proc.set_text_prompt(state=st, prompt=p)
                    ms = o["masks"][:, 0].cpu().numpy(); sc = o["scores"].float().cpu().numpy()
                    for j in range(len(sc)):
                        if ms[j].sum() and sc[j] >= 0.5:
                            recs.append(dict(p=p, s=float(sc[j]), m=ms[j].astype(bool)))
            lab = np.zeros((H, W), np.uint8); inst = np.full((H, W), -1, np.int16)
            order = sorted(range(len(recs)), key=lambda j: (RANK[recs[j]["p"]], recs[j]["s"]))   # last painted wins
            for j in order:
                lab[recs[j]["m"]] = CODE[recs[j]["p"]]; inst[recs[j]["m"]] = j
            for r in recs:
                cnt[r["p"]] = cnt.get(r["p"], 0) + 1
            np.savez_compressed(dst / f"{f.stem}.npz", label=lab, inst=inst, prompt=np.array([r["p"] for r in recs]),
                                score=np.array([r["s"] for r in recs], np.float32),
                                masks=np.packbits(np.stack([r["m"] for r in recs]) if recs else np.zeros((0, H, W), bool), axis=-1))
        log[nm] = dict(sec=round(time.time() - t0, 1), n_inst=cnt)
        print(now(), "sam", nm, log[nm], flush=True)
    (out / "sam" / "log.json").write_text(json.dumps(dict(made=now(), ckpt=str(ck), thr=0.5, autocast="bf16", prompts=PROMPTS,
                                                         priority="person > objects > door > planar > unknown; same level: higher score", log=log), indent=1))


def band_of(inst, D, vm):
    """boundary band: instance-map boundary px (4-neighbour differs, incl. mask vs unknown) whose 7x7 FFS-mesh depth range > 5 %, dilated 6 px"""
    b = np.zeros(inst.shape, bool)
    b[:, 1:] |= inst[:, 1:] != inst[:, :-1]; b[:, :-1] |= inst[:, 1:] != inst[:, :-1]
    b[1:] |= inst[1:] != inst[:-1]; b[:-1] |= inst[1:] != inst[:-1]
    Dz = D.astype(np.float32); big = np.where(Dz > 0, Dz, 0).astype(np.float32); small = np.where(Dz > 0, Dz, 1e3).astype(np.float32)
    mx = cv2.dilate(big, np.ones((7, 7), np.uint8)); mn = cv2.erode(small, np.ones((7, 7), np.uint8))
    jump = (mn < 1e3) & (mx > 0) & ((mx - mn) / np.maximum(mn, 1e-3) > JUMP_REL)
    seed = (b & jump).astype(np.uint8)
    k = cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (2 * BAND_PX + 1, 2 * BAND_PX + 1))
    return cv2.dilate(seed, k).astype(bool) & vm


def plane_label(P, K, D, hit, planes, H, W):
    """check (b): mesh point within 5 cm of a c05pl plane (inside its extent) -> 1 floor / 2 wall / 3 ceiling (nearest), else 0"""
    vv, uu = np.mgrid[0:H, 0:W]
    z = D.astype(np.float64); Xc = np.stack([(uu - K[0, 2]) / K[0, 0] * z, (vv - K[1, 2]) / K[1, 1] * z, z], -1)
    Xw = Xc @ P[:3, :3].T + P[:3, 3]; best = np.full((H, W), 0.05); lab = np.zeros((H, W), np.uint8)
    for p in planes:
        n = np.array(p["n"]); d = np.abs(Xw @ n + p["o"]); e = p["ext"]; u = Xw @ np.array(e["t1"]); v = Xw @ np.array(e["t2"])
        ok = hit & (d < best) & (u >= e["u"][0]) & (u <= e["u"][1]) & (v >= e["v"][0]) & (v <= e["v"][1])
        best[ok] = d[ok]; lab[ok] = CODE[p["kind"] if p["kind"] in PLANAR else "wall"]
    return lab, Xw


def count(out):
    import torch
    import r_v2
    out = Path(out); frozen = r_v2.check_frozen(); P, K, vm, W, H, sel = ruler()
    Dm = np.load(RV / "mesh_depth.npz")["Z"][sel]; planes = json.loads((R / "c05pl/planes_full.json").read_text())["planes"]
    n = len(P); t0 = time.time()
    # ---- labels
    L = {t: np.zeros((n, H, W), np.uint8) for t in LABEL_TAGS}; band = np.zeros((n, H, W), bool); PL = np.zeros((n, H, W), np.uint8)
    pid = np.full((n, H, W), -1, np.int8); hit = np.zeros((n, H, W), bool)
    vv, uu = np.mgrid[0:H, 0:W]; dirs = np.stack([(uu - K[0, 2]) / K[0, 0], (vv - K[1, 2]) / K[1, 1], np.ones((H, W))], -1)
    for k in range(n):
        D = Dm[k].astype(np.float32); hit[k] = (D > 0) & vm
        for t in LABEL_TAGS:
            f = np.load(out / "sam" / t / f"{k:03d}.npz"); L[t][k] = f["label"]
            if t == "tw3_s0":
                band[k] = band_of(f["inst"], D, vm)
        PL[k], Xw = plane_label(P[k], K, D, hit[k], planes, H, W)
        # flatness plane id: SAM planar class (main labels, eroded 3 px) & mesh point within 10 cm of a plane of the matching kind
        lab = L["tw3_s0"][k]; best = np.full((H, W), 0.10)
        for cls in PLANAR:
            m = cv2.erode((lab == CODE[cls]).astype(np.uint8), np.ones((7, 7), np.uint8)).astype(bool) & hit[k]
            for j, p in enumerate(planes):
                if (p["kind"] if p["kind"] in PLANAR else "wall") != cls:
                    continue
                e = p["ext"]; d = np.abs(Xw @ np.array(p["n"]) + p["o"]); u = Xw @ np.array(e["t1"]); v = Xw @ np.array(e["t2"])
                ok = m & (d < best) & (u >= e["u"][0]) & (u <= e["u"][1]) & (v >= e["v"][0]) & (v <= e["v"][1])
                best[ok] = d[ok]; pid[k][ok] = j
    print(now(), "labels ready", round(time.time() - t0), "s", flush=True)
    nh = np.maximum(hit.reshape(n, -1).sum(1), 1).astype(np.float64)
    groups = {"main": L["tw3_s0"], "cand_render": L["c05b3rnl_s0"], "planes3d": PL}
    area = {g: {NAMES[c]: float(np.mean([(hit[k] & (lab[k] == c)).sum() / nh[k] for k in range(n)])) for c in range(len(NAMES))} for g, lab in groups.items()}
    area["band"] = float(np.mean([(hit[k] & band[k]).sum() / nh[k] for k in range(n)]))
    per = {}; flat = {}; persist = {"floater": np.zeros((n, H, W), np.uint8), "behind": np.zeros((n, H, W), np.uint8)}   # number of base maps flagging
    EX = list(range(0, n, 10)); exm = {}
    for nm in BASE + CANDS["c05b3rnl"] + CANDS["c05plnl"]:
        mp = r_v2.Map(str(MAPS[nm])); res = {g: {"floater": np.zeros((n, len(NAMES))), "behind": np.zeros((n, len(NAMES)))} for g in groups}
        bandv = {"floater": np.zeros(n), "behind": np.zeros(n)}; tot = {"floater": np.zeros(n), "behind": np.zeros(n)}
        newc = {g: {"floater": np.zeros((n, len(NAMES))), "behind": np.zeros((n, len(NAMES)))} for g in ("main",)}; newb = {"floater": np.zeros(n), "behind": np.zeros(n)}
        dev = {c: [] for c in PLANAR}
        for k, Tn in enumerate(P):
            _, ed, al = mp.render(np.linalg.inv(Tn), K); ed = ed.cpu().numpy(); al = al.cpu().numpy(); D = Dm[k].astype(np.float32)
            tol = np.maximum(0.05, 0.05 * D); h = hit[k]
            V = {"floater": (al >= 0.5) & h & (ed < D - tol), "behind": (al >= 0.5) & h & (ed > D + tol)}
            for m, v in V.items():
                tot[m][k] = v.sum() / nh[k]; bandv[m][k] = (v & band[k]).sum() / nh[k]
                for g, lab in groups.items():
                    res[g][m][k] = np.bincount(lab[k][v], minlength=len(NAMES)) / nh[k]
                if nm in BASE:
                    persist[m][k] += v
                else:
                    nv = v & (persist[m][k] == 0)
                    newc["main"][m][k] = np.bincount(L["tw3_s0"][k][nv], minlength=len(NAMES)) / nh[k]; newb[m][k] = (nv & band[k]).sum() / nh[k]
                if nm in ("tw3_s0", "c05b3rnl_s0", "c05plnl_s0") and k in EX:
                    exm[(nm, m, k)] = v
            ok = (al >= 0.5) & (pid[k] >= 0)
            if ok.any():
                z = ed[ok].astype(np.float64); X = (dirs[ok] * z[:, None]) @ Tn[:3, :3].T + Tn[:3, 3]; js = pid[k][ok]
                for cls in PLANAR:
                    for j, p in enumerate(planes):
                        if (p["kind"] if p["kind"] in PLANAR else "wall") != cls:
                            continue
                        s = js == j
                        if s.any():
                            dev[cls].append((X[s] @ np.array(p["n"]) + p["o"]).astype(np.float32))
        vj = json.loads(Path(VJSON[nm]).read_text())
        chk = {m: dict(mine=float(tot[m].mean()), verdict_json=float(vj[m]), maxabs_pose=float(np.max(np.abs(tot[m] - np.array(vj["per_pose"][m]))))) for m in tot}
        per[nm] = dict(check=chk, total={m: float(tot[m].mean()) for m in tot}, band={m: float(bandv[m].mean()) for m in tot},
                       cls={g: {m: dict(zip(NAMES, res[g][m].mean(0).tolist())) for m in tot} for g in groups})
        if nm not in BASE:
            per[nm]["new_vs_all_base"] = dict(cls={m: dict(zip(NAMES, newc["main"][m].mean(0).tolist())) for m in tot}, band={m: float(newb[m].mean()) for m in tot},
                                              total={m: float(newc["main"][m].sum(1).mean()) for m in tot})
        fl = {}
        for cls in PLANAR + ("all",):
            d = np.concatenate([x for c in (PLANAR if cls == "all" else (cls,)) for x in dev[c]]) if any(len(dev[c]) for c in (PLANAR if cls == "all" else (cls,))) else np.zeros(0)
            if len(d):
                a = np.abs(d); dc = d[a < 0.30]
                fl[cls] = dict(n_px=int(len(d)), rms_cm=float(np.sqrt(np.mean(d ** 2)) * 100), rms_clip30_cm=float(np.sqrt(np.mean(dc ** 2)) * 100),
                               median_abs_cm=float(np.median(a) * 100), p90_abs_cm=float(np.percentile(a, 90) * 100), share_gt5cm=float((a > 0.05).mean()),
                               signed_median_cm=float(np.median(d) * 100))
        flat[nm] = fl
        print(now(), nm, json.dumps(chk), "flat", {c: round(v["rms_clip30_cm"], 2) for c, v in fl.items()}, flush=True)
        del mp; torch.cuda.empty_cache()
    # ---- excess tables
    def mean_of(names, f):
        return float(np.mean([f(x) for x in names]))
    exc = {}
    for cand, arms in CANDS.items():
        e = {}
        for m in ("floater", "behind"):
            d_tot = mean_of(arms, lambda x: per[x]["total"][m]) - mean_of(BASE, lambda x: per[x]["total"][m])
            row = dict(total_diff=d_tot, by_label_set={})
            for g in groups:
                cl = {c: mean_of(arms, lambda x: per[x]["cls"][g][m][c]) - mean_of(BASE, lambda x: per[x]["cls"][g][m][c]) for c in NAMES}
                base_sd = {c: float(np.std([per[x]["cls"][g][m][c] for x in BASE], ddof=1)) for c in NAMES}
                agg = {"planar": sum(cl[c] for c in PLANAR), "objects": sum(cl[c] for c in OBJ), "door": cl["door"], "person": cl["person"], "unknown": cl["unknown"]}
                row["by_label_set"][g] = dict(diff=cl, base_sd=base_sd, agg_diff=agg, agg_share={a: v / d_tot for a, v in agg.items()},
                                              share={c: cl[c] / d_tot for c in NAMES},
                                              base_area={c: area[g][c] for c in NAMES})
            bd = mean_of(arms, lambda x: per[x]["band"][m]) - mean_of(BASE, lambda x: per[x]["band"][m])
            row["band"] = dict(diff=bd, share=bd / d_tot, area_share=area["band"], ratio_share_over_area=(bd / d_tot) / area["band"],
                               base_sd=float(np.std([per[x]["band"][m] for x in BASE], ddof=1)))
            nw = {c: mean_of(arms, lambda x: per[x]["new_vs_all_base"]["cls"][m][c]) for c in NAMES}; ntot = sum(nw.values())
            row["new_px_not_in_any_base"] = dict(total=ntot, share={c: v / ntot for c, v in nw.items()},
                                                 agg_share={"planar": sum(nw[c] for c in PLANAR) / ntot, "objects": sum(nw[c] for c in OBJ) / ntot,
                                                            "door": nw["door"] / ntot, "person": nw["person"] / ntot, "unknown": nw["unknown"] / ntot},
                                                 band_share=mean_of(arms, lambda x: per[x]["new_vs_all_base"]["band"][m]) / ntot)
            e[m] = row
        exc[cand] = e
    # ---- decision rule (Fable item 1), on floater + behind excess together, main labels
    dec = {}
    for cand in CANDS:
        s = {a: sum(exc[cand][m]["by_label_set"]["main"]["agg_diff"][a] for m in ("floater", "behind")) for a in ("planar", "objects", "door", "person", "unknown")}
        T = sum(exc[cand][m]["total_diff"] for m in ("floater", "behind")); bnd = sum(exc[cand][m]["band"]["diff"] for m in ("floater", "behind"))
        sh = {a: v / T for a, v in s.items()}; bsh = bnd / T
        dec[cand] = dict(excess_total=T, share=sh, band_share=bsh, band_area=area["band"], band_ratio=bsh / area["band"],
                         fires={"planar>=40% -> #2 plane loss": sh["planar"] >= 0.40, "objects>=40% -> #4 per-object MoGe": sh["objects"] >= 0.40,
                                "band>=3x area -> #5 boundary assign": bsh >= 3 * area["band"], "planar<20% (c05pl cannot fix floater by design)": sh["planar"] < 0.20,
                                "person>5% -> person fill/depth off": sh["person"] > 0.05})
    # agreement of SAM labels on the two renders, and SAM planar vs 3D-plane planar
    agree = float(np.mean([(L["tw3_s0"][k] == L["c05b3rnl_s0"][k])[hit[k]].mean() for k in range(n)]))
    sp = np.isin(L["tw3_s0"], [CODE[c] for c in PLANAR]) & hit; pp = (PL > 0) & hit
    pla = dict(sam_planar_area=float(sp.sum() / hit.sum()), plane3d_area=float(pp.sum() / hit.sum()), both_over_sam=float((sp & pp).sum() / max(sp.sum(), 1)),
               both_over_plane3d=float((sp & pp).sum() / max(pp.sum(), 1)))
    st = dict(made=now(), script=__file__, rules=__doc__, ruler_sha=frozen, poses="ruler_v2 side_poses open (200)", maps={k: str(v) for k, v in MAPS.items()},
              planes=str(R / "c05pl/planes_full.json"), band=dict(px=BAND_PX, jump_rel=JUMP_REL, depth="FFS mesh depth (ruler_v2/mesh_depth.npz), 7x7 range"),
              area=area, label_agreement_base_vs_cand_render=agree, planar_label_check=pla, per_map=per, excess=exc, decision=dec, flatness=flat,
              flatness_rule="SAM planar class (main labels) eroded 3 px, al >= 0.5, assigned to the nearest c05pl plane of the same kind within 10 cm of the FFS-mesh point "
                            "and inside its extent; signed distance of the RENDERED expected-depth point to that plane; rms_clip30 = |d| < 30 cm only",
              runtime_s=round(time.time() - t0, 1))
    (out / "stats.json").write_text(json.dumps(st, indent=1))
    # ---- examples: poses with the largest c05b3rnl_s0 floater excess vs tw3_s0 among EX
    COL = {0: (128, 128, 128), 1: (14, 127, 255), 2: (180, 119, 31), 3: (232, 199, 174), 4: (194, 119, 227), 12: (0, 255, 255)}
    for c in OBJ:
        COL[CODE[c]] = (44, 200, 44)
    sc = sorted(EX, key=lambda k: -(exm[("c05b3rnl_s0", "floater", k)].sum() - exm[("tw3_s0", "floater", k)].sum()))[:6]
    for k in sc:
        rgb = cv2.imread(str(out / "rgb" / "c05b3rnl_s0" / f"{k:03d}.png")); rows = []
        for nm in ("tw3_s0", "c05b3rnl_s0", "c05plnl_s0"):
            im = (rgb * 0.45).astype(np.uint8); lab = L["tw3_s0"][k]
            for m, alpha in (("behind", 1.0), ("floater", 1.0)):
                v = exm[(nm, m, k)]
                for cc, col in COL.items():
                    s = v & (lab == cc)
                    im[s] = col if m == "floater" else (np.array(col) * 0.5 + 127).astype(np.uint8)
            bd = cv2.Canny(band[k].astype(np.uint8) * 255, 50, 150) > 0; im[bd] = (255, 255, 255)
            cv2.putText(im, f"{nm}  floater {exm[(nm, 'floater', k)].sum() / nh[k]:.3f}  behind {exm[(nm, 'behind', k)].sum() / nh[k]:.3f}", (10, 28),
                        cv2.FONT_HERSHEY_SIMPLEX, 0.8, (255, 255, 255), 2, cv2.LINE_AA)
            rows.append(cv2.resize(im, (W // 2, H // 2)))
        lab_im = np.zeros((H, W, 3), np.uint8)
        for cc, col in COL.items():
            lab_im[L["tw3_s0"][k] == cc] = col
        lab_im = (lab_im * 0.6 + rgb * 0.4).astype(np.uint8)
        top = np.hstack([cv2.resize(rgb, (W // 2, H // 2)), cv2.resize(lab_im, (W // 2, H // 2))])
        grid = np.vstack([top, np.hstack([rows[0], rows[1]]), np.hstack([rows[2], np.zeros_like(rows[2])])])
        cv2.imwrite(str(out / f"ex_{k:03d}.jpg"), grid, [cv2.IMWRITE_JPEG_QUALITY, 85])
    print(now(), "DONE", json.dumps(dec, indent=1), flush=True)


def floorex(out, top=3):
    """extra examples: the poses (all 200) with the largest floor-class floater excess c05b3rnl_s0 - tw3_s0 -> OUT/exfloor_<k>.jpg + OUT/exfloor.json"""
    import r_v2
    out = Path(out); r_v2.check_frozen(); P, K, vm, W, H, sel = ruler(); Dm = np.load(RV / "mesh_depth.npz")["Z"][sel]
    V = {}
    for nm in ("tw3_s0", "c05b3rnl_s0", "c05plnl_s0"):
        mp = r_v2.Map(str(MAPS[nm])); V[nm] = []
        for k, Tn in enumerate(P):
            _, ed, al = mp.render(np.linalg.inv(Tn), K); ed = ed.cpu().numpy(); al = al.cpu().numpy(); D = Dm[k].astype(np.float32)
            tol = np.maximum(0.05, 0.05 * D); h = (D > 0) & vm
            V[nm].append(np.packbits(np.stack([(al >= 0.5) & h & (ed < D - tol), (al >= 0.5) & h & (ed > D + tol)]), axis=-1))
        del mp
    unp = lambda x: np.unpackbits(x, axis=-1)[..., :W].astype(bool)  # noqa: E731
    lab = [np.load(out / "sam" / "tw3_s0" / f"{k:03d}.npz")["label"] for k in range(len(P))]
    ex = [int((unp(V["c05b3rnl_s0"][k])[0] & (lab[k] == CODE["floor"])).sum()) - int((unp(V["tw3_s0"][k])[0] & (lab[k] == CODE["floor"])).sum()) for k in range(len(P))]
    pick = [int(k) for k in np.argsort(ex)[::-1][:top]]
    COL = {0: (128, 128, 128), 1: (14, 127, 255), 2: (180, 119, 31), 3: (232, 199, 174), 4: (194, 119, 227), 12: (0, 255, 255)}
    for c in OBJ:
        COL[CODE[c]] = (44, 200, 44)
    for k in pick:
        rgb = cv2.imread(str(out / "rgb" / "c05b3rnl_s0" / f"{k:03d}.png")); tiles = []
        for nm in ("tw3_s0", "c05b3rnl_s0", "c05plnl_s0"):
            im = (rgb * 0.45).astype(np.uint8); f, b = unp(V[nm][k])
            for cc, col in COL.items():
                im[b & (lab[k] == cc)] = (np.array(col) * 0.5 + 127).astype(np.uint8); im[f & (lab[k] == cc)] = col
            cv2.putText(im, nm, (10, 28), cv2.FONT_HERSHEY_SIMPLEX, 0.8, (255, 255, 255), 2, cv2.LINE_AA); tiles.append(cv2.resize(im, (W // 2, H // 2)))
        li = np.zeros((H, W, 3), np.uint8)
        for cc, col in COL.items():
            li[lab[k] == cc] = col
        li = (li * 0.6 + rgb * 0.4).astype(np.uint8)
        g = np.vstack([np.hstack([cv2.resize(rgb, (W // 2, H // 2)), cv2.resize(li, (W // 2, H // 2))]), np.hstack(tiles[:2]), np.hstack([tiles[2], np.zeros_like(tiles[2])])])
        cv2.imwrite(str(out / f"exfloor_{k:03d}.jpg"), g, [cv2.IMWRITE_JPEG_QUALITY, 85])
    (out / "exfloor.json").write_text(json.dumps(dict(made=now(), rule="top floor-class floater px excess c05b3rnl_s0 - tw3_s0 over 200 open poses", pick=pick,
                                                      excess_px=[ex[k] for k in pick], n_pose_pos=int(sum(e > 0 for e in ex)), sum_excess_px=int(sum(ex))), indent=1))
    print(now(), "floorex", pick, [ex[k] for k in pick], flush=True)


def perpose(out):
    """per pose x class (main labels) floater / behind fractions for the 8 maps, plus split by rendered depth (<0.5, 0.5-1, 1-2, >2 m) and by
    gap to the mesh |D - ed| (<10 cm, 10-30 cm, 30-100 cm, >1 m) -> OUT/perpose.npz (n_map, metric, pose, class) and OUT/perpose.json summary"""
    import r_v2
    out = Path(out); r_v2.check_frozen(); P, K, vm, W, H, sel = ruler(); Dm = np.load(RV / "mesh_depth.npz")["Z"][sel]; n = len(P)
    lab = [np.load(out / "sam" / "tw3_s0" / f"{k:03d}.npz")["label"] for k in range(n)]
    names = BASE + CANDS["c05b3rnl"] + CANDS["c05plnl"]; ZB = [0, 0.5, 1, 2, 99]; GB = [0, 0.10, 0.30, 1.0, 99]
    C = np.zeros((len(names), 2, n, len(NAMES))); Z = np.zeros((len(names), 2, n, 4)); G = np.zeros((len(names), 2, n, 4))
    for a, nm in enumerate(names):
        mp = r_v2.Map(str(MAPS[nm]))
        for k, Tn in enumerate(P):
            _, ed, al = mp.render(np.linalg.inv(Tn), K); ed = ed.cpu().numpy(); al = al.cpu().numpy(); D = Dm[k].astype(np.float32)
            tol = np.maximum(0.05, 0.05 * D); h = (D > 0) & vm; nh = max(int(h.sum()), 1)
            for m, v in enumerate([(al >= 0.5) & h & (ed < D - tol), (al >= 0.5) & h & (ed > D + tol)]):
                C[a, m, k] = np.bincount(lab[k][v], minlength=len(NAMES)) / nh
                Z[a, m, k] = np.histogram(ed[v], ZB)[0] / nh; G[a, m, k] = np.histogram(np.abs(D - ed)[v], GB)[0] / nh
        del mp
    np.savez_compressed(out / "perpose.npz", C=C, Z=Z, G=G, names=np.array(names), classes=np.array(NAMES), zbins=np.array(ZB), gbins=np.array(GB))
    nb = len(BASE); summ = {}
    for cand, arms in CANDS.items():
        ia = [names.index(x) for x in arms]; s = {}
        for m, mn in enumerate(("floater", "behind")):
            dk = C[ia, m].mean(0) - C[:nb, m].mean(0)            # pose x class excess
            tot = dk.sum(1); order = np.argsort(tot)[::-1]; T = tot.mean() * n
            fl = dk[:, CODE["floor"]]; ofl = np.argsort(fl)[::-1]
            s[mn] = dict(total_diff=float(tot.mean()), top1_pose=int(order[0]), top1_share=float(tot[order[0]] / T), top5_share=float(tot[order[:5]].sum() / T),
                         top10_share=float(tot[order[:10]].sum() / T), n_pose_positive=int((tot > 0).sum()),
                         floor_top1_pose=int(ofl[0]), floor_top1_share_of_floor=float(fl[ofl[0]] / max(fl.sum(), 1e-12)),
                         floor_top3_share_of_floor=float(fl[ofl[:3]].sum() / max(fl.sum(), 1e-12)),
                         share_wo_top5={NAMES[c]: float(np.delete(dk[:, c], order[:5]).sum() / np.delete(tot, order[:5]).sum()) for c in range(len(NAMES))},
                         planar_share_wo_top5=float(sum(np.delete(dk[:, CODE[c]], order[:5]).sum() for c in PLANAR) / np.delete(tot, order[:5]).sum()),
                         objects_share_wo_top5=float(sum(np.delete(dk[:, CODE[c]], order[:5]).sum() for c in OBJ) / np.delete(tot, order[:5]).sum()),
                         by_render_depth={f"{ZB[j]}-{ZB[j + 1]}m": float((Z[ia, m, :, j].mean(0) - Z[:nb, m, :, j].mean(0)).mean() / tot.mean()) for j in range(4)},
                         by_gap_to_mesh={f"{GB[j]}-{GB[j + 1]}m": float((G[ia, m, :, j].mean(0) - G[:nb, m, :, j].mean(0)).mean() / tot.mean()) for j in range(4)})
        summ[cand] = s
    (out / "perpose.json").write_text(json.dumps(dict(made=now(), labels="SAM on tw3_s0 render (main)", summary=summ), indent=1))
    print(now(), json.dumps(summ, indent=1), flush=True)


def blobview(out, poses=(177, 181, 199)):
    """RGB + expected depth of every map at the top-excess poses -> OUT/blob_<k>.jpg (rows = maps; depth colour 0-4 m, turbo)"""
    import r_v2
    out = Path(out); r_v2.check_frozen(); P, K, vm, W, H, sel = ruler()
    names = BASE[:2] + CANDS["c05b3rnl"] + CANDS["c05plnl"]; rows = {k: [] for k in poses}
    for nm in names:
        mp = r_v2.Map(str(MAPS[nm]))
        for k in poses:
            rgb, ed, al = mp.render(np.linalg.inv(P[k]), K); im = cv2.cvtColor((rgb.cpu().numpy() * vm[..., None] * 255).astype(np.uint8), cv2.COLOR_RGB2BGR)
            z = ed.cpu().numpy(); dc = cv2.applyColorMap((np.clip(z / 4.0, 0, 1) * 255).astype(np.uint8), cv2.COLORMAP_TURBO); dc[~vm | (al.cpu().numpy() < 0.5)] = 0
            near = float(((z < 0.5) & (al.cpu().numpy() >= 0.5) & vm).mean())
            cv2.putText(im, f"{nm} near<0.5m {near:.2f}", (10, 30), cv2.FONT_HERSHEY_SIMPLEX, 0.9, (255, 255, 255), 2, cv2.LINE_AA)
            rows[k].append(np.hstack([cv2.resize(im, (W // 2, H // 2)), cv2.resize(dc, (W // 2, H // 2))]))
        del mp
    for k in poses:
        cv2.imwrite(str(out / f"blob_{k:03d}.jpg"), np.vstack(rows[k]), [cv2.IMWRITE_JPEG_QUALITY, 80])
    print(now(), "blobview", poses, flush=True)


if __name__ == "__main__":
    cmd, o = sys.argv[1], sys.argv[2]
    if cmd == "blobview":
        blobview(o); sys.exit()
    {"render": render, "sam": sam, "count": count, "floorex": floorex, "perpose": perpose}[cmd](o)

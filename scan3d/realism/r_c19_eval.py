#!/usr/bin/env python3
"""realism_20261129 c19 - scoring parts of the c19 gate (runs/realism_20261129/c19/GATE.md) that the fixed rulers do not do.
Run AFTER r_heldout.py wrote OUT/heldout.npz (base_s0, base_s1, c19). GPU (detector + renders) - queue only.

detect  the c18 person detector (torchvision fasterrcnn_mobilenet_v3_large_fpn COCO_V1, cached weights, same rule: label person,
        score >= 0.5, box area >= 0.5 % = "person frame"; boxes >= 0.3 recorded) on the 161 G1 frames (r_heldout list:
        appear/common.partner_frames 'partner', photos REC_IMG/<frame>.jpg) -> OUT/g1_person_frames.json (reused if present).
g1      per-frame values of OUT/heldout.npz (keys "<map>__<metric>", frames) -> mean over no-person frames / person frames / all for
        base_s0, base_s1, c19; verdict per metric (lpips lower better, psnr higher better; ssim / psnr_common record) of c19 and base_s1
        vs base_s0 on the NO-PERSON frames: |diff| > 3 x SD -> better / worse, else same; SD = sample SD (ddof 1) of the 5 baseline
        seeds' G1 means from v2/base/g1_seeds.json, which are means over ALL 161 frames (not the no-person subset - stated in the json);
        the paired se / z of the no-person diff is added for information. Person frames: reported only.
duel    blind eye duel base_s0 vs c19 (both via r_v2.Map, R_NO_ISP=1 = what the viewer shows). 8 poses = training keyframe poses of
        c18 hit frames in 2590..3058, evenly spread over that list (linspace); 4 side poses = ruler_v2/side_poses.npz OPEN poses that
        see a "desk point" (box centre of the largest person box of each of the 8 keyframes back-projected at the median fused depth
        inside the box, else inside the box grown 50 % each side, else 2 m; ffsonly_ba2/fused); seen = z 0.3..4 m,
        inside the central 80 % of the image), the 4 with the smallest mean distance to the desk points they see (<= 3 m); missing ones
        are filled by person-keyframe poses moved 30 cm sideways (horizontal camera right, sign alternating) and yawed 20 deg back
        toward the desk point. 12 real pairs (left/right random per pair, seed 20261149) + 2 controls (identical; one sharp vs Gaussian
        blur sigma 3 px), random order -> OUT/duel/pair_NN.jpg + duel/sheet.jpg + duel/duel_pairs.json (public);
        OUT/duel_key.json (HIDDEN: sides, control kinds, expected answers, hole share alpha<0.5 in the valid area per render).
Summary -> OUT/eval_c19.json.
  python r_c19_eval.py OUTDIR [all|detect|g1|duel ...] [--c19 PATH] [--base PATH] [--force-detect]
"""
import json, os, sys, time
from pathlib import Path

os.environ.setdefault("R_NO_ISP", "1")
import cv2
import numpy as np

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE)); sys.path.insert(0, str(HERE.parent / "appear")); sys.path.insert(0, str(HERE.parent / "gsmap"))
R = HERE.parent / "runs/realism_20261129"
RV = R / "ruler_v2"
SCORE, AREA = 0.5, 0.005
SEED = 20261130 + 19
DOWN = np.array([0.0, 1.0, 0.0])   # ba2 world: y down
QUESTION = ("Each image shows two renders (A = left, B = right) of the same room from the same viewpoint. For each pair answer which looks "
            "more like a natural EMPTY room: 'A', 'B', or 'same' (no visible difference). Look for ghosts / smears / half-transparent "
            "blobs where a person might have sat or stood, and for holes (black or see-through areas) that the other image does not have. "
            "Also note any new hole separately. Some pairs are checks.")


def now():
    return time.strftime("%F %T")


def detect(out, force=False):
    p = out / "g1_person_frames.json"
    if p.exists() and not force:
        return json.loads(p.read_text())
    import torch
    import torchvision
    from torchvision.models.detection import FasterRCNN_MobileNet_V3_Large_FPN_Weights, fasterrcnn_mobilenet_v3_large_fpn
    from common import REC_IMG, partner_frames
    fr, _ = partner_frames(); fr = [f for f, k in fr if k == "partner"]
    dev = "cuda" if torch.cuda.is_available() else "cpu"; wts = FasterRCNN_MobileNet_V3_Large_FPN_Weights.COCO_V1
    model = fasterrcnn_mobilenet_v3_large_fpn(weights=wts, weights_backbone=None).to(dev).eval(); per = []
    with torch.no_grad():
        for f in fr:
            bgr = cv2.imread(str(REC_IMG / f"{f:05d}.jpg")); h, w = bgr.shape[:2]
            x = torch.from_numpy(cv2.cvtColor(bgr, cv2.COLOR_BGR2RGB)).float().div(255).permute(2, 0, 1).to(dev)
            r = model([x])[0]; boxes = []
            for b, lab, s in zip(r["boxes"].cpu().numpy(), r["labels"].cpu().numpy(), r["scores"].cpu().numpy()):
                if int(lab) != 1 or float(s) < 0.3:
                    continue
                ar = float((b[2] - b[0]) * (b[3] - b[1]) / (w * h))
                boxes.append(dict(box=[float(v) for v in b], score=float(s), area_share=ar, hit=bool(s >= SCORE and ar >= AREA)))
            per.append(dict(frame=int(f), person=any(b["hit"] for b in boxes), boxes=boxes))
    o = dict(made=now(), script=__file__, rule="c18 rule: COCO person, score >= 0.5, box area >= 0.5 % (boxes >= 0.3 recorded)",
             inputs=dict(images=str(REC_IMG), frames="appear/common.partner_frames 'partner' (r_heldout G1 list)", n_frames=len(per)),
             detector=dict(model="fasterrcnn_mobilenet_v3_large_fpn", weights=str(wts), torchvision=torchvision.__version__, device=dev),
             n_person_frames=sum(p_["person"] for p_ in per), person_frames=[p_["frame"] for p_ in per if p_["person"]],
             no_person_frames=[p_["frame"] for p_ in per if not p_["person"]], per_frame=per)
    p.write_text(json.dumps(o, indent=1)); del model; torch.cuda.empty_cache()
    print("detect", o["n_person_frames"], "person frames of", len(per), flush=True)
    return o


def g1(out, det):
    z = np.load(out / "heldout.npz"); fr = [int(f) for f in z["frames"]]
    pf = set(det["person_frames"]); assert set(fr) == set(det["person_frames"]) | set(det["no_person_frames"]), "G1 frame lists differ"
    isp = np.array([f in pf for f in fr])
    names = sorted({k.split("__")[0] for k in z.files if "__" in k}); mets = ["lpips", "psnr", "ssim", "psnr_common"]
    seeds = json.loads((R / "v2/base/g1_seeds.json").read_text())["table"]
    sd = {m: float(np.std([seeds[k][m] for k in seeds if k.startswith("base_s")], ddof=1)) for m in mets}
    tab = {nm: {m: dict(no_person=float(np.nanmean(z[f"{nm}__{m}"][~isp])) if (~isp).any() else None,
                        person=float(np.nanmean(z[f"{nm}__{m}"][isp])) if isp.any() else None,
                        all=float(np.nanmean(z[f"{nm}__{m}"]))) for m in mets if f"{nm}__{m}" in z.files} for nm in names}
    ver = {}
    for nm in [n for n in ("c19", "base_s1") if n in names and "base_s0" in names]:
        ver[nm] = {}
        for m in mets:
            if f"{nm}__{m}" not in z.files:
                continue
            x = (z[f"{nm}__{m}"] - z[f"base_s0__{m}"])[~isp]; x = x[np.isfinite(x)]; dv = float(x.mean())
            se = float(x.std(ddof=1) / np.sqrt(len(x))) if len(x) > 1 else float("nan")
            low = m == "lpips"
            v = "same" if abs(dv) <= 3 * sd[m] else ("better" if (dv < 0) == low else "worse")
            ver[nm][m] = dict(diff_no_person=dv, seed_sd_all_frames=sd[m], thr=3 * sd[m], verdict=v if m in ("lpips", "psnr") else f"record ({v})",
                              paired_se=se, z=dv / se if se > 0 else None, n=int(len(x)))
    g1_pass = None
    if "c19" in ver:
        g1_pass = all(ver["c19"][m]["verdict"] != "worse" for m in ("lpips", "psnr") if m in ver["c19"])
    return dict(n_frames=len(fr), n_person=int(isp.sum()), n_no_person=int((~isp).sum()), maps=names, means=tab, verdicts_vs_base_s0=ver,
                g1_no_person_not_worse=g1_pass,
                sd_note="seed SD = sample SD (ddof 1) of the 5 baseline seeds' G1 means over ALL 161 frames (v2/base/g1_seeds.json), "
                        "applied to the no-person subset mean diff (the subset SD is not measured; assumption)")


def desk_points(kf, T, K, frames, per):
    from r_v2 import FUSED
    pts = []
    ci = {int(f): c for c, f in enumerate(kf)}
    for f in frames:
        bs = [b for b in per[f]["boxes"] if b["score"] >= SCORE and b["area_share"] >= AREA]
        b = max(bs, key=lambda q: q["area_share"])["box"]; x0, y0, x1, y1 = [int(round(v)) for v in b]
        d = np.load(FUSED / f"{f:05d}.npz"); zm, src = 2.0, "default 2 m"
        for grow in (0.0, 0.5):   # the person box; if it has no fused depth, the box grown by 50 % each side (desk / wall around)
            gx, gy = int(grow * (x1 - x0)), int(grow * (y1 - y0)); ya, yb, xa, xb = max(0, y0 - gy), y1 + gy, max(0, x0 - gx), x1 + gx
            Z = d["Z"][ya:yb, xa:xb]; F = d["F"][ya:yb, xa:xb]; ok = np.isfinite(Z) & (F > 0) & (Z > 0.1)
            if ok.sum() > 20:
                zm, src = float(np.median(Z[ok])), f"fused median, box grown {grow:.0%}"; break
        u, v = (x0 + x1) / 2, (y0 + y1) / 2; Xc = np.array([(u - K[0, 2]) / K[0, 0] * zm, (v - K[1, 2]) / K[1, 1] * zm, zm])
        Tc = T[ci[f]]; pts.append(dict(frame=f, z_m=zm, z_src=src,box=b, p=(Tc[:3, :3] @ Xc + Tc[:3, 3]).tolist()))
    return pts


def make_poses(out):
    from common import cams
    kf, T, K, (W, H), _ = cams(); P = json.loads((R / "c18/persons.json").read_text()); per = {int(p["frame"]): p for p in P["per_frame"]}
    hits = sorted(f for f, p in per.items() if 2590 <= f <= 3058 and any(b["score"] >= SCORE and b["area_share"] >= AREA for b in p["boxes"]))
    sel = [hits[i] for i in np.unique(np.linspace(0, len(hits) - 1, 8).round().astype(int))]
    ci = {int(f): c for c, f in enumerate(kf)}; desks = desk_points(kf, T, K, sel, per); D = np.array([d["p"] for d in desks])
    poses = [T[ci[f]] for f in sel]; meta = [dict(kind="person_kf", frame=f, desk=desks[i]) for i, f in enumerate(sel)]
    sp = np.load(RV / "side_poses.npz"); assert np.allclose(sp["K"], K), "side_poses K != cams Kr"
    cand = []
    for j in sp["open"]:
        Tj = sp["T"][int(j)]; Ti = np.linalg.inv(Tj); Xc = D @ Ti[:3, :3].T + Ti[:3, 3]; z = Xc[:, 2]
        u = K[0, 0] * Xc[:, 0] / np.where(z > 0, z, 1) + K[0, 2]; v = K[1, 1] * Xc[:, 1] / np.where(z > 0, z, 1) + K[1, 2]
        vis = (z > 0.3) & (z < 4.0) & (u > 0.1 * W) & (u < 0.9 * W) & (v > 0.1 * H) & (v < 0.9 * H)
        if vis.any():
            dist = float(np.linalg.norm(D[vis] - Tj[:3, 3], axis=1).mean())
            if dist <= 3.0:
                cand.append((dist, int(j), int(vis.sum())))
    cand.sort()
    for dist, j, nv in cand[:4]:
        poses.append(sp["T"][j]); meta.append(dict(kind="side_open", side_pose=j, mean_dist_m=dist, n_desks_seen=nv))
    k = 0
    while len(poses) < 12:   # fallback: 30 cm sideways + 20 deg yaw back toward the desk point
        f = sel[k % len(sel)]; Tc = T[ci[f]]; R0 = Tc[:3, :3]; o = Tc[:3, 3]; r = R0[:, 0].copy(); r[1] = 0; r /= np.linalg.norm(r)
        s = 1 if k % 2 == 0 else -1; p = o + s * 0.30 * r; tgt = D[k % len(sel)]; best = None
        for s2 in (1, -1):
            a_ = np.deg2rad(20) * s2; c_, sn = np.cos(a_), np.sin(a_); Rn = np.array([[c_, 0, sn], [0, 1, 0], [-sn, 0, c_]]) @ R0
            vv = (tgt - p) / np.linalg.norm(tgt - p); cs = float(Rn[:, 2] @ vv)
            if best is None or cs > best[0]:
                best = (cs, Rn)
        Tn = np.eye(4); Tn[:3, :3] = best[1]; Tn[:3, 3] = p; poses.append(Tn)
        meta.append(dict(kind="side_offset", from_frame=f, side=s, cos_to_desk=best[0])); k += 1
    P_ = np.stack(poses)
    np.savez(out / "duel_poses.npz", T=P_, K=K, size=np.array([W, H]))
    (out / "duel_poses.json").write_text(json.dumps(dict(made=now(), rule=__doc__,n_hits_2590_3058=len(hits),
                                                         n_side_candidates=len(cand), poses=meta), indent=1))
    return P_, K, W, H, meta


def render_all(path, P, K, vm):
    import torch
    from r_v2 import Map
    mp = Map(str(path)); ims, holes = [], []
    for Tn in P:
        rgb, _, al = mp.render(np.linalg.inv(Tn), K, ed=False)
        ims.append(cv2.cvtColor((rgb.cpu().numpy() * 255 + 0.5).astype(np.uint8), cv2.COLOR_RGB2BGR))
        holes.append(float((al.cpu().numpy() < 0.5)[vm].mean()))
    info = dict(mp.info, path=str(path)); del mp; torch.cuda.empty_cache()
    return ims, holes, info


def label(im, s):
    im = im.copy(); cv2.rectangle(im, (0, 0), (70, 44), (0, 0, 0), -1); cv2.putText(im, s, (14, 36), cv2.FONT_HERSHEY_SIMPLEX, 1.3, (255, 255, 255), 3)
    return im


def duel(out, base_p, c19_p):
    from common import cams, vmask
    _, _, _, (W, H), c0 = cams(); vm = vmask(c0, W, H)
    P, K, W, H, meta = make_poses(out)
    A, hA, iA = render_all(base_p, P, K, vm); B, hB, iB = render_all(c19_p, P, K, vm)
    rd = out / "duel_renders"; rd.mkdir(exist_ok=True)
    for i in range(len(P)):
        cv2.imwrite(str(rd / f"base_s0_{i:02d}.png"), A[i]); cv2.imwrite(str(rd / f"c19_{i:02d}.png"), B[i])
    ims = dict(base_s0=A, c19=B); rng = np.random.default_rng(SEED); n = len(P); items = []
    for i in range(n):
        left = "base_s0" if rng.random() < 0.5 else "c19"; right = "c19" if left == "base_s0" else "base_s0"
        items.append(dict(kind="real", pose=i, left=left, right=right, L=ims[left][i], R=ims[right][i]))
    pi = int(rng.integers(n)); src = "base_s0" if rng.random() < 0.5 else "c19"; im = ims[src][pi]
    items.append(dict(kind="control_identical", pose=pi, left=src, right=src, L=im, R=im.copy(), expected="same"))
    pj = int(rng.integers(n)); src = "c19" if rng.random() < 0.5 else "base_s0"; im = ims[src][pj]
    bl = cv2.GaussianBlur(im, (0, 0), 3.0); sharp_left = bool(rng.random() < 0.5)
    items.append(dict(kind="control_blur", pose=pj, left=src + ("" if sharp_left else "_blurred"), right=src + ("_blurred" if sharp_left else ""),
                      L=im if sharp_left else bl, R=bl if sharp_left else im, expected="A" if sharp_left else "B"))
    perm = rng.permutation(len(items)); dd = out / "duel"; dd.mkdir(exist_ok=True); pub, key, thumbs = [], [], []
    for k, ix in enumerate(perm):
        it = items[ix]; gap = np.full((it["L"].shape[0], 12, 3), 128, np.uint8)
        pair = np.concatenate([label(it["L"], "A"), gap, label(it["R"], "B")], 1); fn = f"pair_{k + 1:02d}.jpg"
        cv2.imwrite(str(dd / fn), pair, [cv2.IMWRITE_JPEG_QUALITY, 95])
        thumbs.append(cv2.resize(pair, (pair.shape[1] // 3, pair.shape[0] // 3), interpolation=cv2.INTER_AREA))
        pub.append(dict(pair=k + 1, file=f"duel/{fn}"))
        hs = dict(base_s0=hA[it["pose"]], c19=hB[it["pose"]])
        key.append(dict(pair=k + 1, kind=it["kind"], pose=it["pose"], pose_kind=meta[it["pose"]]["kind"], A=it["left"], B=it["right"],
                        expected=it.get("expected"), hole_share=hs if it["kind"] == "real" else None))
    th = thumbs[0].shape; rows = []
    for r0 in range(0, len(thumbs), 2):
        row = thumbs[r0:r0 + 2] + ([np.zeros(th, np.uint8)] if r0 + 1 >= len(thumbs) else [])
        row = [cv2.putText(t.copy(), f"{r0 + q + 1}", (8, th[0] - 10), cv2.FONT_HERSHEY_SIMPLEX, 0.8, (0, 255, 255), 2) for q, t in enumerate(row)]
        rows.append(np.concatenate([row[0], np.full((th[0], 16, 3), 255, np.uint8), row[1]], 1))
    cv2.imwrite(str(dd / "sheet.jpg"), np.concatenate(rows, 0), [cv2.IMWRITE_JPEG_QUALITY, 90])
    (dd / "duel_pairs.json").write_text(json.dumps(dict(made=now(), question=QUESTION, answers=["A", "B", "same"], pairs=pub,
                                                        sheet="duel/sheet.jpg"), indent=1))
    (out / "duel_key.json").write_text(json.dumps(dict(made=now(), seed=SEED, note="HIDDEN KEY - do not show to the judge",
                                                       rule="PASS needs >= 9/12 real pairs c19 better or same-with-no-ghost, no new hole veto; "
                                                            "a wrongly judged control voids", maps=dict(base_s0=iA, c19=iB), pairs=key), indent=1))
    return dict(n_pairs=len(items), n_real=n, pose_kinds=[m["kind"] for m in meta], hole_mean=dict(base_s0=float(np.mean(hA)), c19=float(np.mean(hB))))


def main():
    from common import BASE_GS
    args = sys.argv[1:]; out = Path(args.pop(0)); out.mkdir(parents=True, exist_ok=True); t0 = time.time()
    opt = lambda k, d: args[args.index(k) + 1] if k in args else d  # noqa: E731
    c19_p = Path(opt("--c19", str(out / "gs/gaussians.pt"))); base_p = Path(opt("--base", str(BASE_GS)))
    parts = [a for a in args if a in ("all", "detect", "g1", "duel")] or ["all"]
    if "all" in parts:
        parts = ["detect", "g1", "duel"]
    sp = out / "eval_c19.json"; o = json.loads(sp.read_text()) if sp.exists() else {}
    o.update(made=now(), script=__file__, rules=__doc__, gate="runs/realism_20261129/c19/GATE.md", inputs=dict(c19=str(c19_p), base_s0=str(base_p),
             heldout_npz=str(out / "heldout.npz"), g1_seeds=str(R / "v2/base/g1_seeds.json"), persons=str(R / "c18/persons.json")))
    det = detect(out, force="--force-detect" in args) if ("detect" in parts or "g1" in parts) else None
    if det is not None:
        o["g1_person"] = dict(n_person_frames=det["n_person_frames"], n_frames=len(det["per_frame"]), file="g1_person_frames.json")
    if "g1" in parts:
        o["g1_split"] = g1(out, det); print(json.dumps(o["g1_split"]["verdicts_vs_base_s0"], indent=1), flush=True)
    if "duel" in parts:
        o["duel"] = duel(out, base_p, c19_p); print("duel", o["duel"], flush=True)
    o["runtime_s"] = round(time.time() - t0, 1); sp.write_text(json.dumps(o, indent=1))


if __name__ == "__main__":
    main()

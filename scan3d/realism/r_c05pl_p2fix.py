#!/usr/bin/env python3
"""c05pl arm P2 FIX depth preview (2026-12-03, user "고쳐서 다시 ㄱ"; NOT trained). CPU only. Same as r_c05pl_p2.py (P2) except:
 (1) furniture masks (c05pl/sam_furn: shelf, cabinet, bookshelf, locker, desk, table, box, refrigerator, whiteboard, monitor, chair, score >= 0.4)
     dilated 5 px are SUBTRACTED from wall / door masks BEFORE lifting, support and plane assignment (r_c05pl_planes.labels patched here;
     planes_full.json itself is not refit);
 (2) only planes the SAME instance supports with its own FFS/BA points (>= 30 within 5 cm); the ray-only (fallback) group is dropped;
 (3) wall / door fill px rejected if MoGe-3 vitg aligned with the c05b3r per-view fit (fused_moge3br_vitg meta a, b) is > 25 cm IN FRONT of
     the plane (furniture in front of the wall); views without a c05b3r fit cannot be checked -> counted ("unchecked"), kept.
 Kept: 6 px erosion, plane >= 3 kf and RMS <= 2 cm, 9x9 occlusion check vs FFS, doors only with own points, cross-view see-through drop.
Out: inputs/fused_p2fix_preview, c05pl/p2fix_preview.json, site/c05pl/ko_<kind>_p2fix.jpg (same 4 scenes as P2).
  python r_c05pl_p2fix.py
"""
import json, sys, time
from pathlib import Path
import cv2
import numpy as np
sys.path.insert(0, str(Path(__file__).resolve().parent))
import r_c05pl_planes as P  # noqa: E402
import r_c05pl_p2 as Q  # noqa: E402
FURN = P.PL / "sam_furn"; OUT = P.R / "inputs/fused_p2fix_preview"; CN = Q.CN; FRONT = 0.25
_labels0 = P.labels
FSTAT = dict(px_removed_from_wall_door=0)


def furn_mask(i, H, W):
    f = np.load(FURN / f"{i:05d}.npz"); n = int(f["shape"][0])
    if n == 0:
        return np.zeros((H, W), bool)
    M = np.unpackbits(f["masks"], axis=-1)[..., :W].astype(bool).any(0)
    return cv2.dilate(M.astype(np.uint8), np.ones((11, 11), np.uint8)).astype(bool)


def labels_fix(i, H, W):
    cls, inst, n, icls = _labels0(i, H, W)
    if n:
        fm = furn_mask(i, H, W) & ((cls == 2) | (cls == 4)); cls = cls.copy(); inst = inst.copy(); cls[fm] = 0; inst[fm] = -1
    return cls, inst, n, icls


def main():
    P.labels = labels_fix   # every lift / assign / check below uses furniture-free wall & door masks
    t0 = time.time(); kf, T, K, W, H, vm = P.cams(); PLN = json.loads((P.PL / "planes_full.json").read_text())
    okpl = {p["id"] for p in PLN["planes"] if p["n_kf"] >= 3 and p["rms_cm"] is not None and p["rms_cm"] <= Q.RMS_MAX}
    D, _ = P.lift(); i0 = P.inst_offsets(kf, H, W); A = P.Assigner(PLN, D, np.ones(len(D["P"]), bool))
    mb = {x["kf"]: x for x in json.loads((P.C05B3R["full"] / "meta.json").read_text())["per_view"]}
    OUT.mkdir(parents=True, exist_ok=True); cache = {}

    def ffs_c(j):
        if j not in cache:
            if len(cache) > 40:
                cache.pop(next(iter(cache)))
            cache[j] = P.ffs_load(int(kf[j]))
        return cache[j]
    tot = {c: dict(empty_in_mask=0, filled=0) for c in CN.values()}
    drops = dict(furniture_px_removed_from_wall_door=0, fallback_dropped=0, moge_front=0, moge_unchecked_kept=0, viol=0, untestable_kept=0, occl=0,
                 door_unsupported=0)
    per = []; npx = W * H
    for ci, i in enumerate(kf):
        f = np.load(P.OUTF["full"] / f"{i:05d}.npz"); Z = f["Z"].copy(); F = f["F"].copy(); S_ = f["S"].copy()
        c0, _, n0, _ = _labels0(i, H, W); cls, inst, n, _ = labels_fix(i, H, W)
        drops["furniture_px_removed_from_wall_door"] += int((((c0 == 2) | (c0 == 4)) & (cls == 0)).sum())
        Zf, mt = ffs_c(ci); row = dict(kf=int(i)); emp = (F == 0) & vm
        for c, nm in CN.items():   # 'empty in mask' counted on the ORIGINAL masks so before / after shares share a denominator
            row[f"empty_{nm}"] = int((emp & (c0 == c)).sum()); tot[nm]["empty_in_mask"] += row[f"empty_{nm}"]
        if n and (inst >= 0).any():
            Zp, pid, _ = A.depth(ci, T[ci], K, cls, inst, i0[ci], Zf, mt); src = A.last_src
            ms = P.inst_masks(inst, n, 6); m6 = np.zeros((H, W), bool)
            for j in range(n):
                m6 |= ms[j]
            cand = emp & m6 & np.isfinite(Zp) & np.isin(pid, list(okpl))
            fb = cand & (src != 1); drops["fallback_dropped"] += int((fb & (cls != 4)).sum()); drops["door_unsupported"] += int((fb & (cls == 4)).sum()); cand &= ~fb
            lmin = -cv2.dilate(np.where(mt, -Zf, -1e9).astype(np.float32), np.ones((9, 9), np.uint8)); lmin[lmin > 1e8] = np.inf
            occ = cand & (Zp > lmin + np.maximum(0.05, 0.05 * lmin)); drops["occl"] += int(occ.sum()); cand &= ~occ
            wd = cand & ((cls == 2) | (cls == 4)); v = mb.get(int(i), {})
            if v.get("a") is not None and v["a"] > 0.2 and (v.get("med_r_fit") or 1) <= 0.25:
                Zm = v["a"] * np.load(P.MOGE / f"{i:05d}.npz")["Z"].astype(np.float64) + v["b"]
                fr = wd & np.isfinite(Zm) & (Zm < Zp - FRONT); drops["moge_front"] += int(fr.sum()); cand &= ~fr
            else:
                drops["moge_unchecked_kept"] += int(wd.sum())
            ys, xs = np.nonzero(cand)
            if len(ys):
                z = Zp[ys, xs]; Pw = P.backproject(ys, xs, z, T[ci], K); viol = np.zeros(len(ys), bool); testable = np.zeros(len(ys), bool)
                for off in P.OFFS:
                    j = ci + off
                    if not 0 <= j < len(kf):
                        continue
                    Zb, mbb = ffs_c(j); zb, u, vv, ok = P.project(Pw, T[j], K, W, H)
                    g = ok & mbb[vv, u]; zr = Zb[vv, u]; testable |= g; viol |= g & (zb < zr - np.maximum(P.TOL_A, P.TOL_R * zr))
                drops["viol"] += int(viol.sum()); drops["untestable_kept"] += int((~testable[~viol]).sum()); ys, xs = ys[~viol], xs[~viol]
                sf = S_[F == 2]; sv = float(np.median(sf)) if len(sf) else float(np.median(S_[F == 1])) if (F == 1).any() else 0.05
                Z[ys, xs] = Zp[ys, xs]; F[ys, xs] = 2; S_[ys, xs] = sv
                for c, nm in CN.items():
                    k = int((cls[ys, xs] == c).sum()); tot[nm]["filled"] += k; row[f"filled_{nm}"] = k
        row["filled"] = int(sum(row.get(f"filled_{nm}", 0) for nm in CN.values())); per.append(row)
        np.savez_compressed(OUT / f"{i:05d}.npz", Z=Z.astype(np.float32), F=F.astype(np.uint8), S=S_)
        if ci % 50 == 0:
            print(f"p2fix {ci}/{len(kf)} filled {row['filled']} {time.time() - t0:.0f}s", flush=True)
    old = json.loads((P.PL / "p2_preview.json").read_text()); byk = {r["kf"]: r for r in per}; obk = {r["kf"]: r for r in old["per_view"]}
    pr = lambda r: {nm: dict(empty_in_mask=r.get(f"empty_{nm}", 0), filled=r.get(f"filled_{nm}", 0), share=r.get(f"filled_{nm}", 0) / max(r.get(f"empty_{nm}", 0), 1)) for nm in CN.values()}
    scenes = {3299: "floor", 625: "wall", 819: "p2top1", 1618: "p2top2"}
    m0 = json.loads((P.OUTF["full"] / "meta.json").read_text()); nf = sum(v["filled"] for v in tot.values())
    res = dict(made=time.strftime("%F %T"), script=__file__, rules=__doc__, overall={nm: dict(v, share=v["filled"] / max(v["empty_in_mask"], 1)) for nm, v in tot.items()},
               overall_P2_before_fix=old["overall"], filled_px=int(nf), filled_px_P2_before_fix=old["filled_px"],
               fill_share_P1=m0["fill_share"], fill_share_P2fix=m0["fill_share"] + nf / (npx * len(kf)), fill_share_P2=old["fill_share_P2"], drops_px=drops,
               scenes={str(k): dict(kind=v, p2fix=pr(byk[k]), p2=pr(obk[k])) for k, v in scenes.items()},
               per_view=[dict(kf=r["kf"], filled=r["filled"], **{f"empty_{nm}": r.get(f"empty_{nm}", 0) for nm in CN.values()},
                              **{f"filled_{nm}": r.get(f"filled_{nm}", 0) for nm in CN.values()}) for r in per],
               note="empty_in_mask on the original planar masks (same denominator as P2); furniture px are therefore counted as not filled")
    (P.PL / "p2fix_preview.json").write_text(json.dumps(res, indent=1)); print("P2FIX", json.dumps({k: v for k, v in res.items() if k not in ("rules", "per_view")}), flush=True)
    for i, kind in scenes.items():
        rgb = cv2.imread(str(P.DUMP / "img" / f"{i:05d}.png"))
        fb_ = np.load(P.C05B3R["full"] / f"{i:05d}.npz"); Zb = fb_["Z"].astype(np.float64); Fb = fb_["F"]
        F1 = np.load(P.OUTF["full"] / f"{i:05d}.npz")["F"]; f2 = np.load(OUT / f"{i:05d}.npz"); Z2 = f2["Z"].astype(np.float64); F2 = f2["F"]
        okb = (Fb > 0) & np.isfinite(Zb)
        if okb.sum() < 1000:
            okb = (np.load(Q.OUT / f"{i:05d}.npz")["F"] > 0)   # same colour range rule as the P2 picture
            Zr = np.load(Q.OUT / f"{i:05d}.npz")["Z"].astype(np.float64)
        else:
            Zr = Zb
        lo, hi = np.percentile(Zr[okb], 2), np.percentile(Zr[okb], 98); new = (F2 > 0) & (F1 == 0); r = byk[i]; ro = obk[i]
        nn = r["filled"]; ne = sum(r.get(f"empty_{c}", 0) for c in CN.values())
        lines = [f"키프레임 {i} · P2 고침 (가구 거름, 미리보기)", "• 가구 마스크(선반·캐비닛·책상 등)를 벽·문에서 뺌",
                 "• 그 마스크 자기 점이 받쳐 주는 평면으로만 채움", "• MoGe 가 평면보다 25 cm 넘게 앞이면 (가구) 안 채움",
                 f"• 채움: {nn:,} / 빈 마스크 화소 {ne:,} ({nn / max(ne, 1) * 100:.0f} %)", f"  (고치기 전 P2: {ro['filled']:,})",
                 "  " + " · ".join(f"{k} {r.get(f'filled_{c}', 0) / max(r.get(f'empty_{c}', 0), 1) * 100:.0f}%" for c, k in (("floor", "바닥"), ("wall", "벽"), ("ceiling", "천장"), ("door", "문")) if r.get(f'empty_{c}', 0))]
        im = Q.panel_img(rgb, Z2, (F2 > 0) & np.isfinite(Z2), new, lo, hi, K, "P2 고침: 가구 거름", lines, (255, 140, 200), "③ 면 방향 · 흰 선 안 = 빈 곳을 새로 채운 곳")
        im.convert("RGB").save(Q.SITE / f"ko_{kind}_p2fix.jpg", quality=90)
    print("DONE", round(time.time() - t0, 1), flush=True)


if __name__ == "__main__":
    main()

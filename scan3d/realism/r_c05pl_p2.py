#!/usr/bin/env python3
"""c05pl arm P2 DEPTH PREVIEW (2026-12-03, user request after seeing P1; NOT trained, no gate). CPU only.
P2 = P1 (inputs/fused_pl, full map) + EMPTY px (F == 0, inside the 7x7-eroded undistortion area) filled with plane depth when ALL hold:
 (a) px inside its SAM instance mask eroded by 6 px;
 (b) plane (planes_full.json) has >= 3 keyframes and inlier RMS <= 2.0 cm (all fitted planes: 0.8-1.5 cm);
 (c) ray hits the plane inside its extent (+0.3 m), 0.1 < z <= 6 m (r_c05pl_planes.Assigner, same supported / ray-fallback choice as P1)
     and the plane depth is not behind the 9x9 local MIN of any measured FFS depth by more than max(5 cm, 5 %) (occlusion check);
 (d) door masks: only if the door instance's own FFS/BA points support a plane (supported); never by ray fallback.
 Cross-view free-space rule of P1 (neighbours +-6/+-12 FFS, 3 cm / 3 %): P2 px seen THROUGH by a neighbour are dropped; untestable px are
 KEPT (empty areas usually have no neighbour FFS either) - counted.
New px get F = 2 (fill), S = the median S of the frame's existing F == 2 px (fallback: median of F == 1 S).
Out: inputs/fused_p2_preview (full map, preview only), c05pl/p2_preview.json, site/c05pl/ko_<kind>_p2.jpg (+ ko_<kind>_before_c05b3r.jpg /
ko_<kind>_after_c05pl.jpg for NEW scenes only, same layout as the existing ko_* pictures).
  python r_c05pl_p2.py
"""
import json, sys, time
from pathlib import Path
import cv2
import numpy as np
sys.path.insert(0, str(Path(__file__).resolve().parent))
import r_c05pl_planes as P  # noqa: E402
SITE = Path("/mnt/c/Users/a3162/scan3d_handoff/site/c05pl"); OUT = P.R / "inputs/fused_p2_preview"
FONT = "/mnt/c/Windows/Fonts/malgun.ttf"; FONTB = "/mnt/c/Windows/Fonts/malgunbd.ttf"
CN = {1: "floor", 2: "wall", 3: "ceiling", 4: "door"}; RMS_MAX = 2.0


def normals(Z, K):
    H, W = Z.shape; v, u = np.mgrid[0:H, 0:W]; X = np.stack([(u - K[0, 2]) / K[0, 0] * Z, (v - K[1, 2]) / K[1, 1] * Z, Z], -1)
    dx = np.zeros_like(X); dy = np.zeros_like(X); dx[:, 1:-1] = X[:, 2:] - X[:, :-2]; dy[1:-1] = X[2:] - X[:-2]
    n = np.cross(dx, dy); n /= np.maximum(np.linalg.norm(n, axis=-1, keepdims=True), 1e-9); return n


def panel_img(rgb, Zx, ok, outline, lo, hi, K, title, lines, col_title, lab3):
    from PIL import Image, ImageDraw, ImageFont
    H, W = Zx.shape
    d = np.clip((Zx - lo) / (hi - lo), 0, 1); col = cv2.applyColorMap((np.nan_to_num(d) * 255).astype(np.uint8), cv2.COLORMAP_TURBO); col[~ok] = 0
    nn = normals(np.where(ok, Zx, np.nan), K); fin = np.isfinite(nn).all(-1); ncol = ((np.nan_to_num(nn) * 0.5 + 0.5) * 255).astype(np.uint8)[..., ::-1].copy(); ncol[~ok | ~fin] = 0
    e = cv2.dilate(outline.astype(np.uint8), np.ones((3, 3), np.uint8)) - cv2.erode(outline.astype(np.uint8), np.ones((3, 3), np.uint8)); ncol[e > 0] = (255, 255, 255)
    txt = np.full((H, W, 3), (32, 30, 30), np.uint8)
    img = np.vstack([np.hstack([rgb, col]), np.hstack([ncol, txt])])
    im = Image.fromarray(img[..., ::-1].copy()); dr = ImageDraw.Draw(im); fb = ImageFont.truetype(FONTB, 26); f = ImageFont.truetype(FONT, 26); ft = ImageFont.truetype(FONTB, 34)
    for (x, y, s) in ((10, 10, "① 원본 사진"), (W + 10, 10, "② 깊이: 파랑=가까움 · 빨강=멂 · 검정=깊이 없음"), (10, H + 10, lab3)):
        bb = dr.textbbox((x + 8, y + 6), s, font=fb); dr.rectangle([bb[0] - 8, bb[1] - 6, bb[2] + 8, bb[3] + 6], fill=(0, 0, 0)); dr.text((x + 8, y + 6), s, font=fb, fill=(255, 255, 255))
    dr.text((W + 30, H + 30), title, font=ft, fill=col_title); y = H + 90
    for s in lines:
        dr.text((W + 30, y), s, font=f, fill=(235, 235, 235)); y += 42
    return im


def main():
    t0 = time.time(); kf, T, K, W, H, vm = P.cams(); PLN = json.loads((P.PL / "planes_full.json").read_text())
    if "--images" in sys.argv:   # pictures only, from an existing preview run
        return pictures(json.loads((P.PL / "p2_preview.json").read_text()), kf, K, t0)
    okpl = {p["id"] for p in PLN["planes"] if p["n_kf"] >= 3 and p["rms_cm"] is not None and p["rms_cm"] <= RMS_MAX}
    D, _ = P.lift(); i0 = P.inst_offsets(kf, H, W); keep = np.ones(len(D["P"]), bool); A = P.Assigner(PLN, D, keep)
    OUT.mkdir(parents=True, exist_ok=True); cache = {}   # own preview dir; a re-run rewrites the same deterministic files

    def ffs_c(j):
        if j not in cache:
            if len(cache) > 40:
                cache.pop(next(iter(cache)))
            cache[j] = P.ffs_load(int(kf[j]))
        return cache[j]
    tot = {c: dict(empty_in_mask=0, filled=0) for c in CN.values()}; tot_src = dict(supported=0, fallback=0); drops = dict(viol=0, untestable_kept=0, occl=0, door_unsupported=0)
    per = []; npx = W * H
    for ci, i in enumerate(kf):
        f = np.load(P.OUTF["full"] / f"{i:05d}.npz"); Z = f["Z"].copy(); F = f["F"].copy(); S_ = f["S"].copy()
        cls, inst, n, _ = P.labels(i, H, W); Zf, mt = ffs_c(ci); row = dict(kf=int(i))
        emp = (F == 0) & vm
        for c, nm in CN.items():
            tot[nm]["empty_in_mask"] += int((emp & (cls == c)).sum()); row[f"empty_{nm}"] = int((emp & (cls == c)).sum())
        if n:
            Zp, pid, _ = A.depth(ci, T[ci], K, cls, inst, i0[ci], Zf, mt); src = A.last_src
            ms = P.inst_masks(inst, n, 6); m6 = np.zeros((H, W), bool)
            for j in range(n):
                m6 |= ms[j]
            cand = emp & m6 & np.isfinite(Zp) & np.isin(pid, list(okpl))
            door_uns = cand & (cls == 4) & (src != 1); drops["door_unsupported"] += int(door_uns.sum()); cand &= ~door_uns
            lmin = -cv2.dilate(np.where(mt, -Zf, -1e9).astype(np.float32), np.ones((9, 9), np.uint8)); lmin[lmin > 1e8] = np.inf
            occ = cand & (Zp > lmin + np.maximum(0.05, 0.05 * lmin)); drops["occl"] += int(occ.sum()); cand &= ~occ
            ys, xs = np.nonzero(cand)
            if len(ys):
                z = Zp[ys, xs]; Pw = P.backproject(ys, xs, z, T[ci], K); viol = np.zeros(len(ys), bool); testable = np.zeros(len(ys), bool)
                for off in P.OFFS:
                    j = ci + off
                    if not 0 <= j < len(kf):
                        continue
                    Zb, mb = ffs_c(j); zb, u, v, ok = P.project(Pw, T[j], K, W, H)
                    g = ok & mb[v, u]; zr = Zb[v, u]; testable |= g; viol |= g & (zb < zr - np.maximum(P.TOL_A, P.TOL_R * zr))
                drops["viol"] += int(viol.sum()); drops["untestable_kept"] += int((~testable).sum())
                ys, xs = ys[~viol], xs[~viol]
                sf = S_[F == 2]; sv = float(np.median(sf)) if len(sf) else float(np.median(S_[F == 1])) if (F == 1).any() else 0.05
                Z[ys, xs] = Zp[ys, xs]; F[ys, xs] = 2; S_[ys, xs] = sv
                for c, nm in CN.items():
                    k = int((cls[ys, xs] == c).sum()); tot[nm]["filled"] += k; row[f"filled_{nm}"] = k
                tot_src["supported"] += int((src[ys, xs] == 1).sum()); tot_src["fallback"] += int((src[ys, xs] == 2).sum())
        row["filled"] = int(sum(row.get(f"filled_{nm}", 0) for nm in CN.values())); per.append(row)
        np.savez_compressed(OUT / f"{i:05d}.npz", Z=Z.astype(np.float32), F=F.astype(np.uint8), S=S_)
        if ci % 50 == 0:
            print(f"p2 {ci}/{len(kf)} filled {row['filled']} {time.time() - t0:.0f}s", flush=True)
    pr = lambda r: {nm: dict(empty_in_mask=r.get(f"empty_{nm}", 0), filled=r.get(f"filled_{nm}", 0),
                             share=r.get(f"filled_{nm}", 0) / max(r.get(f"empty_{nm}", 0), 1)) for nm in CN.values()}
    byk = {r["kf"]: r for r in per}
    top = []   # 2 most-filled frames, >= 30 keyframes apart from each other and from 625 / 3299
    pos = {int(k): n for n, k in enumerate(kf)}
    for r in sorted(per, key=lambda r: -r["filled"]):
        if all(abs(pos[r["kf"]] - pos[k]) >= 30 for k in top + [625, 3299]):
            top.append(r["kf"])
        if len(top) == 2:
            break
    m0 = json.loads((P.OUTF["full"] / "meta.json").read_text())
    res = dict(made=time.strftime("%F %T"), script=__file__, rules=__doc__, planes_used=sorted(okpl), rms_max_cm=RMS_MAX,
               overall={nm: dict(v, share=v["filled"] / max(v["empty_in_mask"], 1)) for nm, v in tot.items()},
               filled_px=int(sum(v["filled"] for v in tot.values())), filled_share_of_frame=float(sum(v["filled"] for v in tot.values()) / (npx * len(kf))),
               fill_share_P1=m0["fill_share"], fill_share_P2=m0["fill_share"] + float(sum(v["filled"] for v in tot.values()) / (npx * len(kf))),
               filled_by_src=tot_src, drops_px=drops, kf625=pr(byk[625]), kf3299=pr(byk[3299]), top_kf=top, top=[dict(kf=k, **pr(byk[k])) for k in top],
               note="empty_in_mask = F == 0 px of P1 inside the undistortion area and inside a planar SAM mask (not eroded); filled = P2 px")
    res["per_view"] = [dict(kf=r["kf"], filled=r["filled"], **{f"empty_{nm}": r.get(f"empty_{nm}", 0) for nm in CN.values()},
                            **{f"filled_{nm}": r.get(f"filled_{nm}", 0) for nm in CN.values()}) for r in per]
    (P.PL / "p2_preview.json").write_text(json.dumps(res, indent=1)); print("P2", json.dumps({k: v for k, v in res.items() if k not in ("rules", "per_view")}), flush=True)
    pictures(res, kf, K, t0)


def pictures(res, kf, K, t0):
    byk = {r["kf"]: r for r in res["per_view"]}; top = res["top_kf"]
    scenes = [("floor", 3299, "바닥이 많은 장면"), ("wall", 625, "벽이 많은 장면")] + [(f"p2top{k + 1}", t, f"P2 가 가장 많이 채운 장면 {k + 1}") for k, t in enumerate(top)]
    for kind, i, desc in scenes:
        ci = int(np.nonzero(kf == i)[0][0]); rgb = cv2.imread(str(P.DUMP / "img" / f"{i:05d}.png"))
        fb = np.load(P.C05B3R["full"] / f"{i:05d}.npz"); Zb = fb["Z"].astype(np.float64); Fb = fb["F"]
        f1 = np.load(P.OUTF["full"] / f"{i:05d}.npz"); Z1 = f1["Z"].astype(np.float64); F1 = f1["F"]
        f2 = np.load(OUT / f"{i:05d}.npz"); Z2 = f2["Z"].astype(np.float64); F2 = f2["F"]
        okb = (Fb > 0) & np.isfinite(Zb)
        if okb.sum() < 1000:   # c05b3r has (almost) no depth in this frame -> colour range from P2
            okb = (F2 > 0) & np.isfinite(Z2)
        lo, hi = np.percentile(Zb[okb], 2), np.percentile(Zb[okb], 98)
        new = (F2 > 0) & (F1 == 0); rep1 = (F1 == 2) & (Z1 != Zb); r = byk[i]
        nn = sum(r.get(f"filled_{c}", 0) for c in CN.values()); ne = sum(r.get(f"empty_{c}", 0) for c in CN.values())  # keys by class name
        lines = [f"{desc} · 키프레임 {i}", "• P1 (MoGe 메움 → 평면) 위에 더해서,", "  빈 곳(검정)도 평면 깊이로 채움 (학습 안 함, 미리보기)",
                 "• 조건: 마스크 안쪽 6 px · 평면은 3 장 이상에서 확인 ·", "  가려짐 검사 · 문은 문 자체 점이 있을 때만",
                 f"• 이 장면: 빈 마스크 화소 {ne:,} 중 {nn:,} 채움 ({nn / max(ne, 1) * 100:.0f} %)",
                 "  " + " · ".join(f"{k} {r.get(f'filled_{c}', 0) / max(r.get(f'empty_{c}', 0), 1) * 100:.0f}%" for c, k in (("floor", "바닥"), ("wall", "벽"), ("ceiling", "천장"), ("door", "문")) if r.get(f'empty_{c}', 0)),
                 "• 주의: SAM 이 '벽'이라고 한 가구 앞면은", "  뒤 벽 평면에 붙어 버릴 수 있음 (② 에서 확인)"]
        im = panel_img(rgb, Z2, (F2 > 0) & np.isfinite(Z2), new, lo, hi, K, "P2: 빈 곳도 평면 (미리보기)", lines, (120, 200, 255),
                       "③ 면 방향 · 흰 선 안 = 빈 곳을 새로 채운 곳")
        im.convert("RGB").save(SITE / f"ko_{kind}_p2.jpg", quality=90)
        if kind.startswith("p2top"):   # new scenes also need before / after pictures in the same layout (existing floor/wall ones untouched)
            for nm, Zx, Fx, ttl, colr, outl, lab in (("before_c05b3r", Zb, Fb, "전: 지금 방식 (c05b3r)", (255, 190, 90), np.zeros_like(new), "③ 면 방향"),
                                                     ("after_c05pl", Z1, F1, "후: 평면 채우기 (c05pl)", (110, 220, 140), rep1, "③ 면 방향 · 흰 선 안 = 평면으로 바꾼 곳")):
                ln = [f"{desc} · 키프레임 {i}", "• 측정 깊이(FFS)는 전·후 똑같음",
                      "• P1: SAM 이 바닥·벽·천장·문이라고 한 곳에서" if nm == "after_c05pl" else "• FFS + AI(MoGe) 메움",
                      "  AI(MoGe)가 메운 픽셀만 → 평면 깊이로" if nm == "after_c05pl" else "• 검정 = 깊이 없음"]
                im = panel_img(rgb, Zx, (Fx > 0) & np.isfinite(Zx), outl, lo, hi, K, ttl, ln, colr, lab)
                f = SITE / f"ko_{kind}_{nm}.jpg"
                if not f.exists():
                    im.convert("RGB").save(f, quality=90)
    print("DONE", time.time() - t0, [s[:2] for s in scenes], flush=True)


if __name__ == "__main__":
    main()

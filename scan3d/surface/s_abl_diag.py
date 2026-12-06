#!/usr/bin/env python3
"""surface_20261205 ablation diagnostics (user 12-06 evening: HOW do normals help?). CPU only (Open3D/Embree ray casts), no training.

arm ARM : per arm cache ablation/diag/ARM.npz from the arm's observed-cull mesh (bake/cull.ply) and uncut mesh (mesh_nocull/*_nocull.ply):
          at 62 sample keyframes (orders 4, 12, ..., 492; BA2 pose, half-res 480x270 K_half = MonoSDF data resolution) per pixel: cull-mesh
          z-depth, cull-mesh face normal (camera frame, facing the camera), uncut-mesh hit. For ARM = v3 also the view count of the uncut-mesh
          surface point (every 2nd px; keyframes 1..493 whose half-res z-buffer of the same mesh agrees within max(3 cm, 2 % z) = the cull rule)
          -> the "poorly observed" region (< 3 keyframes) used for ALL arms (v3 = no plane, no normals = neutral geometry).
          At the 3 fixed cameras (ablation/cams): z-depth (ablation/diag/ARM_zcamK.npy) and normal-colour render (renders/ARM_ncamK.png,
          colour R = x right, G = -y up, B = -z toward camera, (n + 1) / 2).
page    : regions (arm independent, from the keyframe photos, 16x16 px box): poor = v3 view count < 3; white = not poor, grey mean > 150 and
          gradient mean < 30th pct; textured = not poor, gradient mean > 70th pct. Per arm and region: planarity = median plane-fit RMS (cm) of
          16x16 tiles (>= 75 % region, >= 90 % cull hits); coverage = cull-mesh hits / uncut-mesh hits; flat noise = median angle between
          normals 2 px apart (non-edge px); edge sharpness = mean max angle between normals 2 px either side of photo Canny edges.
          Pairs (v2-v4, v5-v3, v6-v2): 95 % bootstrap CI over the 62 frames of the paired difference (frame sampling only - training-seed
          noise NOT measured, n = 1) -> "차이 없음/잡음 수준" if the CI contains 0 or |diff| < 5 % of the value. Paired depth difference per
          region (median |dz| cm, share > 2 cm) and signed-cm heatmaps at the 3 fixed cameras (site/ablation/diff_A_B_camK.jpg).
          Writes ablation/diag/diag.json and the HTML fragment ablation/diag/diag.html (included by s_abl_page.py).
python s_abl_diag.py arm ARM | page"""
import json, sys, time
from pathlib import Path
import numpy as np, cv2
sys.path.insert(0, str(Path(__file__).resolve().parent.parent / "mvsa"))
from m_common import cams, DUMP  # noqa

R = Path("/home/system/scanner/StereoDepthSeg-gsmap/scan3d/runs/surface_20261205"); A = R / "ablation"; DG = A / "diag"
SITE = Path("/mnt/c/Users/a3162/scan3d_handoff/site"); OUTD = SITE / "ablation"
FOL = {"v2": "monosdf_v2", "v3": "monosdf_v3", "v4_plane_nonormal": "monosdf_v4_plane_nonormal", "v5_noplane_normal": "monosdf_v5_noplane_normal",
       "v6_plane_moge3n": "monosdf_v6_plane_moge3n"}
ORDS = list(range(4, 494, 8))
PAIRS = [("v2", "v4_plane_nonormal", "평면 O: 법선 O − 법선 X"), ("v5_noplane_normal", "v3", "평면 X: 법선 O − 법선 X"), ("v6_plane_moge3n", "v2", "평면 O: MoGe-3 − MoGe-2")]
REG = [("white", "흰 벽·민무늬 면"), ("textured", "무늬 많은 곳"), ("poor", "덜 본 곳 (키프레임 3장 미만)")]


def log(*a):
    print(time.strftime("%H:%M:%S"), *a, flush=True)


def scene(path):
    import open3d as o3d
    m = o3d.io.read_triangle_mesh(str(path)); m.compute_triangle_normals()
    sc = o3d.t.geometry.RaycastingScene(); sc.add_triangles(o3d.t.geometry.TriangleMesh.from_legacy(m))
    return sc, np.asarray(m.triangle_normals)


def cast(sc, C, Rm, K, W, H, step=1):
    import open3d as o3d
    ys, xs = np.mgrid[0:H:step, 0:W:step]
    d = np.stack([(xs - K[0, 2]) / K[0, 0], (ys - K[1, 2]) / K[1, 1], np.ones_like(xs, float)], -1)   # keyframe px convention as the cull
    dw = d.reshape(-1, 3) @ Rm.T
    h = sc.cast_rays(o3d.core.Tensor(np.concatenate([np.broadcast_to(C, dw.shape), dw], 1).astype(np.float32)))
    return h["t_hit"].numpy().reshape(ys.shape), h["primitive_ids"].numpy().astype(np.int64).reshape(ys.shape), dw.reshape(*ys.shape, 3)


def cam_normals(pid, z, dw, FN, Rm):
    ok = np.isfinite(z); N = np.zeros(z.shape + (3,), np.float32); n = FN[pid[ok]]
    n = np.where(((n * dw[ok]).sum(1) > 0)[:, None], -n, n); N[ok] = (n @ Rm).astype(np.float32)   # world -> camera: R^T n  (row form n @ R)
    return N


def ncol(N, ok):
    img = np.stack([(N[..., 0] + 1) / 2, (-N[..., 1] + 1) / 2, (-N[..., 2] + 1) / 2], -1); img[~ok] = (0.14, 0.13, 0.13)
    return (np.clip(img[..., ::-1], 0, 1) * 255).astype(np.uint8)


def khalf():
    kf, T, K, W, H, vm = cams(); Kh = K.copy(); Kh[0, 0] /= 2; Kh[1, 1] /= 2; Kh[0, 2] = (K[0, 2] + 0.5) / 2 - 0.5; Kh[1, 2] = (K[1, 2] + 0.5) / 2 - 0.5
    return kf, T, Kh, W // 2, H // 2


def arm(k):
    t0 = time.time(); DG.mkdir(parents=True, exist_ok=True); (A / "renders").mkdir(exist_ok=True); o = R / FOL[k]
    kf, T, Kh, w, h = khalf()
    sc, FN = scene(o / "bake/cull.ply"); su, _ = scene(o / f"mesh_nocull/{FOL[k]}_nocull.ply")
    Z = np.full((len(ORDS), h, w), np.nan, np.float16); NN = np.zeros((len(ORDS), h, w, 3), np.int8); HU = np.zeros((len(ORDS), h, w), bool)
    for j, ci in enumerate(ORDS):
        Rm, C = T[ci][:3, :3], T[ci][:3, 3]
        z, pid, dw = cast(sc, C, Rm, Kh, w, h); Z[j] = z.astype(np.float16); NN[j] = np.round(cam_normals(pid, z, dw, FN, Rm) * 127).astype(np.int8)
        zu, _, _ = cast(su, C, Rm, Kh, w, h); HU[j] = np.isfinite(zu)
    out = dict(Z=Z, N=NN, HU=HU)
    if k == "v3":   # view count of the uncut-mesh surface (every 2nd px) - the neutral "poorly observed" region
        P = []
        for j, ci in enumerate(ORDS):
            Rm, C = T[ci][:3, :3], T[ci][:3, 3]; zu, _, dw = cast(su, C, Rm, Kh, w, h, step=2); P.append(C + dw * zu[..., None])
        P = np.stack(P); shp = P.shape[:3]; P = P.reshape(-1, 3); okp = np.isfinite(P).all(1); cnt = np.zeros(len(P), np.int16)
        for ci in range(1, len(kf)):
            Rm, C = T[ci][:3, :3], T[ci][:3, 3]; zb, _, _ = cast(su, C, Rm, Kh, w, h)
            Pc = (P[okp] - C) @ Rm; z = Pc[:, 2]; ok = (z > 0.05) & (z < 5.0); zz = np.where(ok, z, 1)
            u = np.round(Pc[:, 0] / zz * Kh[0, 0] + Kh[0, 2]).astype(int); v = np.round(Pc[:, 1] / zz * Kh[1, 1] + Kh[1, 2]).astype(int)
            ok &= (u >= 0) & (u < w) & (v >= 0) & (v < h); idx = np.where(ok)[0]
            zr = zb[v[idx], u[idx]]; idx = idx[np.abs(z[idx] - zr) < np.maximum(0.03, 0.02 * z[idx])]
            sub = np.where(okp)[0][idx]; cnt[sub] += 1
            if ci % 100 == 0:
                log(f"viewcount {ci}/{len(kf) - 1} {time.time() - t0:.0f}s")
        cnt[~okp] = -1; out["VC"] = cnt.reshape(shp)
    np.savez_compressed(DG / f"{k}.npz", **out)
    cj = [json.loads((A / "cams" / f"cam{c}.json").read_text()) for c in range(3)]
    for c, cc in enumerate(cj):
        Kc = np.array(cc["K"]); Rm = np.array(cc["R_c2w"]); C = np.array(cc["cam_world"])
        ys, xs = np.mgrid[0:480, 0:960]; d = np.stack([(xs + 0.5 - Kc[0, 2]) / Kc[0, 0], (ys + 0.5 - Kc[1, 2]) / Kc[1, 1], np.ones_like(xs, float)], -1).reshape(-1, 3) @ Rm.T
        import open3d as o3d
        hh = sc.cast_rays(o3d.core.Tensor(np.concatenate([np.broadcast_to(C, d.shape), d], 1).astype(np.float32)))
        z = hh["t_hit"].numpy().reshape(480, 960); pid = hh["primitive_ids"].numpy().astype(np.int64).reshape(480, 960)
        np.save(DG / f"{k}_zcam{c}.npy", z.astype(np.float32))
        cv2.imwrite(str(A / "renders" / f"{k}_ncam{c}.png"), ncol(cam_normals(pid, z, d.reshape(480, 960, 3), FN, Rm), np.isfinite(z)))
    log("arm", k, "done", round(time.time() - t0, 1), "s")


def nang(N, dy, dx):
    a = N[:, max(0, -dy):N.shape[1] - max(0, dy), max(0, -dx):N.shape[2] - max(0, dx)]; b = N[:, max(0, dy):, max(0, dx):][:, :a.shape[1], :a.shape[2]]
    return np.degrees(np.arccos(np.clip((a * b).sum(-1), -1, 1)))


def metrics(d, regs, kf, T, Kh, w, h, edges):
    Z = d["Z"].astype(np.float32); N = d["N"].astype(np.float32) / 127; ok = np.isfinite(Z); nf = len(ORDS)
    Nn = N / np.maximum(np.linalg.norm(N, axis=-1, keepdims=True), 1e-6)
    ah = np.zeros_like(Z); av = np.zeros_like(Z)
    ah[:, :, 2:-2] = nang(Nn, 0, 4)[:, :, :w - 4]; av[:, 2:-2, :] = nang(Nn, 4, 0)[:, :h - 4, :]
    okh = np.zeros_like(ok); okh[:, :, 2:-2] = ok[:, :, :-4] & ok[:, :, 4:]; okv = np.zeros_like(ok); okv[:, 2:-2] = ok[:, :-4] & ok[:, 4:]
    amax = np.maximum(np.where(okh, ah, 0), np.where(okv, av, 0)); okn = okh & okv
    ys, xs = np.mgrid[0:h, 0:w]; res = {}
    for rk, _ in REG:
        M = regs[rk]; per = {"plan": [], "cov": [], "flat": [], "edge": []}
        for j in range(nf):
            m = M[j]; z = Z[j]; tl = []
            for y in range(0, h - 15, 16):
                for x in range(0, w - 15, 16):
                    if m[y:y + 16, x:x + 16].mean() < 0.75 or ok[j, y:y + 16, x:x + 16].mean() < 0.9:
                        continue
                    zz = z[y:y + 16, x:x + 16]; g = np.isfinite(zz)
                    P = np.stack([(xs[y:y + 16, x:x + 16] - Kh[0, 2]) / Kh[0, 0] * zz, (ys[y:y + 16, x:x + 16] - Kh[1, 2]) / Kh[1, 1] * zz, zz], -1)[g]
                    s = np.linalg.svd(P - P.mean(0), compute_uv=False); tl.append(s[2] / np.sqrt(len(P)) * 100)
            per["plan"].append(np.median(tl) if tl else np.nan)
            hu = m & d["HU"][j]; per["cov"].append((ok[j] & hu).sum() / max(hu.sum(), 1) if hu.sum() > 50 else np.nan)
            fm = m & okn[j] & ~edges[j]; per["flat"].append(np.median(amax[j][fm]) if fm.sum() > 50 else np.nan)
            em = m & okn[j] & edges[j]; per["edge"].append(amax[j][em].mean() if em.sum() > 20 else np.nan)
        res[rk] = {k: np.array(v, float) for k, v in per.items()}
    return res, Z


def regions():
    kf, T, Kh, w, h = khalf(); v3 = np.load(DG / "v3.npz"); VC = v3["VC"]
    white, tex, poor, edges = [], [], [], []
    G = []
    for ci in ORDS:
        g = cv2.cvtColor(cv2.resize(cv2.imread(str(DUMP / "img" / f"{int(kf[ci]):05d}.png")), (w, h), interpolation=cv2.INTER_AREA), cv2.COLOR_BGR2GRAY)
        gm = cv2.blur(np.hypot(cv2.Sobel(g, cv2.CV_32F, 1, 0), cv2.Sobel(g, cv2.CV_32F, 0, 1)), (16, 16)); G.append((cv2.blur(g.astype(np.float32), (16, 16)), gm))
        edges.append(cv2.Canny(cv2.GaussianBlur(g, (3, 3), 0), 50, 150) > 0)
    allg = np.concatenate([gm.ravel() for _, gm in G]); lo, hi = np.percentile(allg, 30), np.percentile(allg, 70)
    for j, (bm, gm) in enumerate(G):
        vc = cv2.resize(VC[j].astype(np.float32), (w, h), interpolation=cv2.INTER_NEAREST); p = (vc >= 0) & (vc < 3)
        poor.append(p); white.append(~p & (bm > 150) & (gm < lo)); tex.append(~p & (gm > hi))
    return dict(white=np.array(white), textured=np.array(tex), poor=np.array(poor)), np.array(edges), dict(grad_p30=float(lo), grad_p70=float(hi))


def boot(a, b, n=2000):
    g = np.isfinite(a) & np.isfinite(b); a, b = a[g], b[g]
    if len(a) < 5:
        return None
    rng = np.random.default_rng(0); d = a - b; idx = rng.integers(0, len(d), (n, len(d))); bm = np.nanmean(d[idx], 1)
    return dict(diff=float(d.mean()), ci=[float(np.percentile(bm, 2.5)), float(np.percentile(bm, 97.5))], base=float(np.mean(b)), n=int(len(d)))


def verdict(bt):
    if bt is None:
        return "—"
    noise = bt["ci"][0] <= 0 <= bt["ci"][1] or abs(bt["diff"]) < 0.05 * abs(bt["base"])
    return ("차이 없음/잡음 수준" if noise else "차이 있음(프레임 표본 기준)") + f' ({bt["diff"]:+.3f}, 95% [{bt["ci"][0]:+.3f}, {bt["ci"][1]:+.3f}])'


def heat(d):
    a = np.clip(d / 5.0, -1, 1); img = np.zeros(d.shape + (3,), np.float32)
    img[..., 2] = np.where(a > 0, 1, 1 + a); img[..., 1] = 1 - np.abs(a); img[..., 0] = np.where(a < 0, 1, 1 - a)   # BGR: + red, - blue, 0 white
    img[~np.isfinite(d)] = (0.14, 0.13, 0.13); return (img * 255).astype(np.uint8)


def page():
    t0 = time.time(); OUTD.mkdir(parents=True, exist_ok=True); kf, T, Kh, w, h = khalf()
    have = [k for k in FOL if (DG / f"{k}.npz").exists()]
    if "v3" not in have:
        log("no v3 diag yet"); return
    regs, edges, rinfo = regions(); M = {}; Zs = {}
    for k in have:
        M[k], Zs[k] = metrics(np.load(DG / f"{k}.npz"), regs, kf, T, Kh, w, h, edges)
    summ = {k: {rk: {mk: float(np.nanmedian(v)) if np.isfinite(v).any() else None for mk, v in M[k][rk].items()} for rk, _ in REG} for k in have}
    pairs = []
    for a, b, lab in PAIRS:
        if a not in have or b not in have:
            pairs.append(dict(a=a, b=b, label=lab, ready=False)); continue
        P = dict(a=a, b=b, label=lab, ready=True, regions={}, imgs=[])
        dz = (Zs[a] - Zs[b]) * 100
        for rk, _ in REG:
            m = regs[rk] & np.isfinite(dz); v = np.abs(dz[m])
            P["regions"][rk] = dict(med_abs_dz_cm=float(np.median(v)) if len(v) else None, share_gt2cm=float((v > 2).mean()) if len(v) else None,
                                    metrics={mk: boot(M[a][rk][mk], M[b][rk][mk]) for mk in ("plan", "cov", "flat", "edge")})
        for c in range(3):
            za = np.load(DG / f"{a}_zcam{c}.npy"); zb = np.load(DG / f"{b}_zcam{c}.npy"); fn = f"diff_{a}_{b}_cam{c}.jpg"
            cv2.imwrite(str(OUTD / fn), heat((za - zb) * 100), [cv2.IMWRITE_JPEG_QUALITY, 90]); P["imgs"].append(f"ablation/{fn}")
        pairs.append(P)
    for k in have:
        for c in range(3):
            src = A / "renders" / f"{k}_ncam{c}.png"
            if src.exists():
                cv2.imwrite(str(OUTD / f"{k}_ncam{c}.jpg"), cv2.imread(str(src)), [cv2.IMWRITE_JPEG_QUALITY, 90])
    rshare = {rk: float(regs[rk].mean()) for rk, _ in REG}
    js = dict(made=time.strftime("%F %T"), script=__file__, rule=__doc__, arms=have, regions_px_share=rshare, region_info=rinfo, summary=summ,
              pairs=pairs, runtime_s=round(time.time() - t0, 1))
    (DG / "diag.json").write_text(json.dumps(js, indent=1, default=float))
    # HTML fragment
    RN = dict(REG); MK = [("plan", "평면 잔차 cm"), ("cov", "남은 면 비율"), ("flat", "평평한 곳 법선 흔들림 °"), ("edge", "모서리 날카로움 °")]
    H = ['<h2>법선이 어떻게 작용하나 (참고)</h2><div class="note">모두 참고. 한 번씩만 돌림 (n = 1). 학습을 다시 돌린 잡음(시드 차이)은 재지 못했습니다. '
         '아래 "차이 없음/잡음 수준" 은 62개 키프레임을 다시 뽑는 부트스트랩 95 % 구간이 0 을 포함하거나 차이가 5 % 미만일 때입니다. '
         '"차이 있음" 이라도 시드 잡음은 포함되지 않은 판정입니다.</div>']
    for P in pairs:
        if not P["ready"]:
            H.append(f'<h3>{P["label"]} ({P["a"]} − {P["b"]})</h3><div class="sm">아직 없음</div>'); continue
        rr = P["regions"]; conc = sorted([(rr[rk]["med_abs_dz_cm"] or 0, RN[rk]) for rk, _ in REG], reverse=True)
        H.append(f'<h3>{P["label"]} ({P["a"]} − {P["b"]})</h3><div class="sm">깊이차 색: 빨강 = 앞 판이 더 멂(+), 파랑 = 더 가까움(−), 흰색 = 0, ±5 cm 에서 포화, 회색 = 둘 중 하나 면 없음</div>'
                 '<div class="imgs3">' + "".join(f'<a href="{p}" target="_blank"><img src="{p}"></a>' for p in P["imgs"]) + '</div>'
                 f'<div class="note">참고: |깊이차| 중앙값 (키프레임 62장) — ' + " · ".join(f'{n} {v:.2f} cm' for v, n in conc) +
                 f' · 2 cm 넘는 비율 ' + " · ".join(f'{RN[rk]} {100 * (rr[rk]["share_gt2cm"] or 0):.1f}%' for rk, _ in REG) + f'. 가장 큰 곳: {conc[0][1]}.</div>')
        H.append('<table class="n"><tr><th>영역</th>' + "".join(f'<th>{t} (앞−뒤)</th>' for _, t in MK) + '</tr>' + "".join(
            f'<tr><td>{RN[rk]}</td>' + "".join(f'<td>{verdict(rr[rk]["metrics"][mk])}</td>' for mk, _ in MK) + '</tr>' for rk, _ in REG) + '</table>')
    H.append('<h3>판별 영역 숫자 (참고, 키프레임 62장 중앙값)</h3><table class="n"><tr><th>판</th><th>영역</th>' + "".join(f'<th>{t}</th>' for _, t in MK) + '</tr>')
    for k in have:
        for rk, _ in REG:
            s = summ[k][rk]
            H.append(f'<tr><td>{k}</td><td>{RN[rk]}</td>' + "".join(f'<td>{"—" if s[mk] is None else (f"{s[mk]:.3f}")}</td>' for mk, _ in MK) + '</tr>')
    H.append('</table><div class="note sm">영역 (사진 기준, 판과 무관): 흰 벽·민무늬 = 16 px 평균 밝기 &gt; 150 이고 밝기 기울기 하위 30 %; 무늬 많은 곳 = 기울기 상위 30 %; '
             f'덜 본 곳 = v3 (평면 X·법선 X) 안 자른 메시 기준 그 점을 보는 키프레임 3장 미만. 화소 비율: ' + " · ".join(f'{RN[rk]} {100 * rshare[rk]:.1f}%' for rk, _ in REG) +
             '.<br>평면 잔차 = 16×16 칸 안 메시 점의 평면 맞춤 RMS (무늬 많은 곳은 물체 경계가 섞여 원래 큼). 남은 면 비율 = 본 공간 자르기 뒤 메시가 맞은 화소 / 안 자른 메시가 맞은 화소. '
             '평평한 곳 법선 흔들림 = 사진 모서리가 아닌 화소에서 4 px 떨어진 법선끼리 각도 중앙값 (작을수록 고름). 모서리 날카로움 = 사진 Canny 모서리 화소에서 양옆 법선 각도 평균 (클수록 모서리가 살아 있음).</div>')
    H.append('<h3>법선 색 그림 (같은 카메라, 평평한 벽·바닥은 한 가지 고른 색이면 평평)</h3><table class="g">' + "".join(
        f'<tr><th class="r">{k}</th><td>' + "".join(f'<a href="ablation/{k}_ncam{c}.jpg" target="_blank"><img class="w3" src="ablation/{k}_ncam{c}.jpg"></a>' for c in range(3)) + '</td></tr>'
        for k in ["v2", "v4_plane_nonormal", "v5_noplane_normal", "v3", "v6_plane_moge3n"] if k in have) + '</table><div class="sm">색: 빨강 = 오른쪽, 초록 = 위, 파랑 = 카메라 쪽 (카메라 기준 면 법선)</div>')
    (DG / "diag.html").write_text("\n".join(H), encoding="utf-8"); log("page diag done", round(time.time() - t0, 1), "s")


if __name__ == "__main__":
    arm(sys.argv[2]) if sys.argv[1] == "arm" else page()

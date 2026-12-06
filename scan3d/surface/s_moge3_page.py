#!/usr/bin/env python3
"""surface_20261205: quick page site/moge3_normals.html = MoGe-2 (depth_moge_n) vs MoGe-3 vitg (surface_20261205/moge3_vitg_n) camera normals.
4 keyframes: photo | MoGe-2 | MoGe-3, normal colour R = x (right), G = -y (up), B = -z (toward camera), (n + 1) / 2.
Reference numbers: (1) angle between the two models per pixel (every 4th px, both masks on), median per frame -> median / p90 over all 494 frames;
(2) wall flatness: per shown frame, auto-picked 64x64 px wall patch = window (stride 32) whose MVSA depth_all_chk points (F == 1, all valid)
fit a plane with RMS < 5 mm and whose plane normal is within 10 deg of horizontal (world up = plane_v1 floor normal, BA2 pose); lowest RMS wins.
Per model: spread = median angle of the patch normals to their own mean (deg, 0 = perfectly flat), and angle mean vs the MVSA plane normal.
python s_moge3_page.py"""
import json, sys, time
from pathlib import Path
import cv2, numpy as np
sys.path.insert(0, str(Path(__file__).resolve().parent.parent / "mvsa"))
from m_common import cams, DUMP, V2, OUT as MV  # noqa

N2 = V2 / "depth_moge_n"; N3 = Path("/home/system/scanner/StereoDepthSeg-gsmap/scan3d/runs/surface_20261205/moge3_vitg_n")
SITE = Path("/mnt/c/Users/a3162/scan3d_handoff/site"); OD = SITE / "moge3n"; ORD = [444, 348, 100, 250]


def ncol(N, C):
    img = np.stack([(N[..., 0] + 1) / 2, (-N[..., 1] + 1) / 2, (-N[..., 2] + 1) / 2], -1); img[~C] = 0.15
    return (np.clip(img[..., ::-1], 0, 1) * 255).astype(np.uint8)


def ang(X, Y):
    return np.degrees(np.arccos(np.clip((X * Y).sum(-1), -1, 1)))


def wall_patch(Z, K, up_cam, S=64, st=32):
    H, W = Z.shape; best = None
    for y in range(0, H - S + 1, st):
        for x in range(0, W - S + 1, st):
            z = Z[y:y + S, x:x + S]
            if not np.isfinite(z).all():
                continue
            ys, xs = np.mgrid[y:y + S, x:x + S]; P = np.stack([(xs - K[0, 2]) / K[0, 0] * z, (ys - K[1, 2]) / K[1, 1] * z, z], -1).reshape(-1, 3)
            c = P.mean(0); _, s, vt = np.linalg.svd(P - c, full_matrices=False); n = vt[2]; rms = s[2] / np.sqrt(len(P))
            if n @ c > 0:
                n = -n
            if rms < 0.005 and abs(n @ up_cam) < np.sin(np.radians(10)) and (best is None or rms < best[0]):
                best = (rms, x, y, n)
    return best


def main():
    t0 = time.time(); OD.mkdir(parents=True, exist_ok=True)
    kf, T, K, W, H, vm = cams(); up = np.load(MV / "plane_v1/planes.npz")["surf_n"][0].astype(np.float64)   # floor normal (d = n.X + o, + = above) = up; only abs(n.up) used
    # (1) all frames
    med = []
    for i in kf:
        a = np.load(N2 / f"{int(i):05d}.npz"); b = np.load(N3 / f"{int(i):05d}.npz"); m = (a["C"] > 0) & (b["C"] > 0)
        m[1::4] = False; m[:, 1::4] = False; m[2::4] = False; m[:, 2::4] = False; m[3::4] = False; m[:, 3::4] = False
        med.append(float(np.median(ang(a["N"][m].astype(np.float32), b["N"][m].astype(np.float32)))))
    rows, cards = [], []
    for o in ORD:
        i = int(kf[o]); nm = f"{i:05d}"; im = cv2.imread(str(DUMP / "img" / f"{nm}.png"))
        a = np.load(N2 / f"{nm}.npz"); b = np.load(N3 / f"{nm}.npz"); A = a["N"].astype(np.float32); B = b["N"].astype(np.float32)
        d = np.load(MV / "depth_all_chk" / f"{nm}.npz"); Z = np.where((d["F"] == 1) & np.isfinite(d["Z"]), d["Z"], np.nan)
        up_cam = T[o][:3, :3].T @ up; wp = wall_patch(Z, K, up_cam); ph = im.copy(); r = dict(kf=i, order=o, angle_med_frame=med[o])
        if wp:
            rms, x, y, n = wp; pa = A[y:y + 64, x:x + 64].reshape(-1, 3); pb = B[y:y + 64, x:x + 64].reshape(-1, 3)
            ma = pa.mean(0); ma /= np.linalg.norm(ma); mb = pb.mean(0); mb /= np.linalg.norm(mb)
            r.update(patch_xy=[x, y], plane_rms_mm=round(rms * 1000, 2), spread2=float(np.median(ang(pa, ma))), spread3=float(np.median(ang(pb, mb))),
                     vs_plane2=float(ang(ma, n)), vs_plane3=float(ang(mb, n)))
            for img in (ph,):
                cv2.rectangle(img, (x, y), (x + 63, y + 63), (0, 255, 255), 3)
        rows.append(r)
        for tag, img in (("photo", ph), ("m2", ncol(A, a["C"] > 0)), ("m3", ncol(B, b["C"] > 0))):
            cv2.imwrite(str(OD / f"{nm}_{tag}.jpg"), cv2.resize(img, (640, 360), interpolation=cv2.INTER_AREA), [cv2.IMWRITE_JPEG_QUALITY, 88])
        cap = f"키프레임 {i}" + (f" · 세로 평면 조각(노란 네모, 벽·가구 옆면) 퍼짐: MoGe-2 {r['spread2']:.2f}° / MoGe-3 {r['spread3']:.2f}° · MVSA 평면과 각도: {r['vs_plane2']:.1f}° / {r['vs_plane3']:.1f}° (평면 RMS {r['plane_rms_mm']} mm)" if wp else " · 조건 맞는 세로 평면 조각 없음")
        cards.append(f'<div class="row"><div class="cap">{cap} · 두 모델 각도차 중앙값 {med[o]:.2f}°</div><div class="imgs">' +
                     "".join(f'<figure><img src="moge3n/{nm}_{t}.jpg"><figcaption>{c}</figcaption></figure>' for t, c in (("photo", "사진"), ("m2", "MoGe-2 법선"), ("m3", "MoGe-3 vitg 법선"))) + "</div></div>")
    meta = json.loads((N3 / "meta.json").read_text())
    html = f"""<!DOCTYPE html><html lang="ko"><head><meta charset="utf-8"><meta name="viewport" content="width=device-width,initial-scale=1"><title>MoGe-2 vs MoGe-3 법선</title>
<style>body{{font-family:system-ui,'Malgun Gothic',sans-serif;margin:16px;background:#16161a;color:#e8e8ea}} h1{{font-size:20px}} .sm{{color:#9a9aa3;font-size:12px}}
.row{{margin:14px 0}} .cap{{margin-bottom:4px;font-size:14px}} .imgs{{display:grid;grid-template-columns:repeat(3,1fr);gap:6px}} figure{{margin:0}} img{{width:100%;display:block;border-radius:3px}}
figcaption{{font-size:12px;color:#9a9aa3}} .note{{background:#22222a;border-left:3px solid #6a6a80;padding:8px 12px;font-size:14px}} td,th{{border:1px solid #33333a;padding:4px 8px}} table{{border-collapse:collapse;font-size:13px}}</style></head><body>
<h1>MoGe-2 vs MoGe-3 vitg 법선 (카메라 기준)</h1>
<div class="sm">만든 시각 {time.strftime('%Y-%m-%d %H:%M')} · 색: 빨강 = 오른쪽, 초록 = 위, 파랑 = 카메라 쪽 · MoGe-3: fp16 (인코더 fp16), fov_x 는 우리 Kr 에서 (모델이 K 전체는 안 받음)</div>
<div class="note">참고: 두 모델 픽셀 각도차 중앙값 (494 프레임, 프레임별 중앙값의) 중앙값 <b>{np.median(med):.2f}°</b>, 90 % 값 {np.percentile(med, 90):.2f}°.<br>
참고: 세로 평면 조각(자동 선택: MVSA 깊이가 평면에 잘 맞고 수직인 64×64 칸, 벽이나 가구 옆면일 수 있음) "퍼짐" = 조각 안 법선이 자기 평균에서 벌어진 각도의 중앙값 (0 에 가까울수록 평평). "MVSA 평면과 각도" = 같은 조각을 MVSA 깊이로 평면 맞춤한 법선과의 각도.</div>
{''.join(cards)}
<div class="sm">MoGe-3 실행: {meta.get('runtime_s')} s, 프레임당 {meta.get('per_frame_s_median')} s, GPU 최대 {meta.get('gpu_max_alloc_gb')} GB · 저장: runs/surface_20261205/moge3_vitg_n (depth_moge_n 과 같은 형식)</div>
</body></html>"""
    (SITE / "moge3_normals.html").write_text(html, encoding="utf-8")
    s = dict(made=time.strftime("%F %T"), script=__file__, rule=__doc__, angle_med_all=float(np.median(med)), angle_p90=float(np.percentile(med, 90)), frames=rows, runtime_s=round(time.time() - t0, 1))
    (N3.parent / "ablation" / "moge3_normals_page.json").write_text(json.dumps(s, indent=1)); print(json.dumps({k: v for k, v in s.items() if k != "rule"}))


if __name__ == "__main__":
    main()

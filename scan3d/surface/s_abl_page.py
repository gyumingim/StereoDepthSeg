#!/usr/bin/env python3
"""surface_20261205 ablation page: site/ablation_2x2.html (Korean, no conclusion) = 2x2 (plane snapping O/X x normals O/X: v2 / v4 / v5 / v3)
+ MoGe-3-normal row (v6). Per cell the 3 fixed-camera neural-texture renders (ablation/renders/ARM_camK.png -> site/ablation/ARM_camK.jpg) and
reference numbers: faces kept after the observed cull + open edges (bake/cull.json), floor median vs the plane_v1 floor on the cull mesh
(floorchk/cull.json cells p50, s_monosdf_floor.py), final training losses (mean of the last 20 logged v2loss lines = last ~10k iters, and the
last line), depth-mask coverage of the data. Also adds the new GLBs to site/mesh_compare.html MESHES (backup once, idempotent).
python s_abl_page.py   (re-run after every arm)"""
import json, re, shutil, time
from pathlib import Path
import cv2, numpy as np

R = Path("/home/system/scanner/StereoDepthSeg-gsmap/scan3d/runs/surface_20261205"); A = R / "ablation"
SITE = Path("/mnt/c/Users/a3162/scan3d_handoff/site"); OUTD = SITE / "ablation"
ARMS = {  # key: (folder, plane, normals, compare-page name, data dir)
    "v2": ("monosdf_v2", "O", "O (MoGe-2)", None, R / "monosdf/data/scan1"),
    "v4_plane_nonormal": ("monosdf_v4_plane_nonormal", "O", "X", "v4 평면O·법선X (신경망 색)", None),
    "v5_noplane_normal": ("monosdf_v5_noplane_normal", "X", "O (MoGe-2)", "v5 평면X·법선O (신경망 색)", None),
    "v3": ("monosdf_v3", "X", "X", "v3 평면X·법선X (신경망 색)", None),
    "v6_plane_moge3n": ("monosdf_v6_plane_moge3n", "O", "O (MoGe-3)", "v6 평면O·법선 MoGe-3 (신경망 색)", None),
}
LRE = re.compile(r"v2loss step (\d+): depth_l1_m ([\d.]+) rgb ([\d.]+) eik ([\d.]+) n_l1 ([\d.]+) n_cos ([\d.]+) total ([\d.]+)")


def jl(p):
    try:
        return json.loads(Path(p).read_text())
    except Exception:
        return None


def losses(o):
    logs = sorted([p for p in o.glob("full*.log") if "stopped" not in p.name], key=lambda p: p.stat().st_mtime)
    rows = [tuple(float(x) for x in m.groups()[1:]) for p in logs for m in LRE.finditer(p.read_text(errors="ignore"))]
    if not rows:
        return None
    a = np.array(rows); return dict(n_lines=len(a), last20=a[-20:].mean(0).round(4).tolist(), last=a[-1].round(4).tolist(),
                                    last_step=int(LRE.findall(logs[-1].read_text(errors="ignore"))[-1][0]), logs=[str(p) for p in logs])


def mask_mean(d):
    m = jl(d / "meta.json") or {}
    if "mask_mean" in m:
        return m["mask_mean"]
    c = A / f"maskmean_{d.parent.parent.name}.json"
    if not c.exists():
        v = float(np.mean([np.load(p).mean() for p in sorted(d.glob("*_mask.npy"))])); c.write_text(json.dumps(dict(mask_mean=v, data=str(d))))
    return json.loads(c.read_text())["mask_mean"]


def info(k):
    fol, pl, nm, cn, d = ARMS[k]; o = R / fol; d = d or (o / "data/scan1")
    cu = jl(o / "bake/cull.json"); fl = jl(o / "floorchk/cull.json"); tr = (o / "train_runs.log").read_text() if (o / "train_runs.log").exists() else ""
    imgs = []
    OUTD.mkdir(parents=True, exist_ok=True)
    for c in range(3):
        src = A / "renders" / f"{k}_cam{c}.png"; dst = OUTD / f"{k}_cam{c}.jpg"
        if src.exists():
            if not dst.exists() or dst.stat().st_mtime < src.stat().st_mtime:
                cv2.imwrite(str(dst), cv2.imread(str(src)), [cv2.IMWRITE_JPEG_QUALITY, 90])
            imgs.append(f"ablation/{dst.name}")
        else:
            imgs.append(None)
    glb = SITE / "mvsa" / f"monosdf_{k}_neuraltex.glb"
    st = "완료" if glb.exists() and all(imgs) else ("학습 중" if "start full" in tr and "end full rc 0" not in tr else ("학습 끝, 후처리 중" if "end full rc 0" in tr else "대기"))
    return dict(key=k, plane=pl, normals=nm, status=st, imgs=imgs, glb=f"mvsa/{glb.name}" if glb.exists() else None, cull=cu,
                floor_p50=(fl or {}).get("res", {}).get("cells", {}).get("pct", {}).get("p50"), floor_n=(fl or {}).get("res", {}).get("cells", {}).get("n"),
                collapses=tr.count("COLLAPSE"), loss=losses(o), mask_mean=mask_mean(d) if d.exists() else None, name=cn)


def fmt(v, f="{:,}"):
    return "—" if v is None else f.format(v)


def cell(i, label):
    if i is None:
        return '<td class="na">해당 없음</td>'
    ims = "".join(f'<a href="{p}" target="_blank"><img src="{p}" loading="lazy" alt="{i["key"]} 카메라 {c}"></a>' if p else f'<div class="ph">카메라 {c}: 아직 없음</div>'
                  for c, p in enumerate(i["imgs"]))
    return f'<td><div class="lab">{label} <span class="key">{i["key"]}</span> <span class="st">{i["status"]}</span></div>{ims}</td>'


def main():
    try:
        import s_abl_diag; s_abl_diag.page()
    except Exception as e:
        print("diag page FAILED", repr(e), flush=True)
    frag = (A / "diag/diag.html").read_text(encoding="utf-8") if (A / "diag/diag.html").exists() else ""
    I = {k: info(k) for k in ARMS}
    rows = []
    for k, i in I.items():
        cu = i["cull"] or {}; L = i["loss"]; nrm = i["normals"] != "X"
        ls = ("—" if not L else f'{L["last20"][0]:.4f} / {L["last20"][1]:.4f} / {L["last20"][2]:.4f} / ' +
              (f'{L["last20"][3]:.3f} / {L["last20"][4]:.3f}' if nrm else "— / —") + f' <span class="sm">(마지막 단계 {L["last_step"]:,})</span>')
        rows.append(f'<tr><td>{k}</td><td>{i["plane"]}</td><td>{i["normals"]}</td><td>{i["status"]}{"<br><span class=sm>붕괴 후 새로 시작 " + str(i["collapses"]) + "회</span>" if i["collapses"] else ""}</td>'
                    f'<td>{fmt(cu.get("faces_kept"))} <span class="sm">({fmt(cu.get("kept_pct"), "{}%")})</span></td><td>{fmt(cu.get("open_edges"))}</td>'
                    f'<td>{fmt(i["floor_p50"], "{:+.2f} cm")}</td><td>{fmt(i["mask_mean"], "{:.3f}")}</td><td>{ls}</td>'
                    f'<td>{"<a href=" + chr(34) + i["glb"] + chr(34) + ">GLB</a>" if i["glb"] else "—"}</td></tr>')
    g = I
    html = f"""<!DOCTYPE html><html lang="ko"><head><meta charset="utf-8"><meta name="viewport" content="width=device-width,initial-scale=1">
<title>MonoSDF 비교: 평면 붙이기 × 법선</title><style>
body{{font-family:system-ui,'Malgun Gothic',sans-serif;margin:16px;background:#16161a;color:#e8e8ea;line-height:1.5}}
h1{{font-size:20px;margin:0 0 6px}} h2{{font-size:16px;margin:22px 0 6px}} .sm{{color:#9a9aa3;font-size:12px}}
table.g{{border-collapse:collapse;width:100%;table-layout:fixed}} table.g td,table.g th{{border:1px solid #33333a;padding:6px;vertical-align:top}}
table.g th{{background:#22222a}} table.g th.r{{width:120px}} table.g img{{width:100%;display:block;margin:0 0 4px;border-radius:3px}}
.lab{{font-weight:600;margin-bottom:4px}} .key{{color:#9a9aa3;font-weight:400;font-size:12px}} .st{{font-size:12px;background:#2c2c36;padding:1px 6px;border-radius:8px}}
.na{{color:#666;text-align:center;vertical-align:middle!important}} .ph{{background:#202026;color:#777;height:80px;display:flex;align-items:center;justify-content:center;margin-bottom:4px}}
table.n{{border-collapse:collapse;font-size:13px}} table.n td,table.n th{{border:1px solid #33333a;padding:4px 8px;text-align:right}} table.n td:first-child{{text-align:left}}
.imgs3{{display:grid;grid-template-columns:repeat(3,1fr);gap:4px}} .imgs3 img,img.w3{{width:100%;display:block}} img.w3{{width:32.5%;display:inline-block;margin-right:.5%}} h3{{font-size:15px;margin:16px 0 4px}}
.note{{background:#22222a;border-left:3px solid #6a6a80;padding:8px 12px;margin:10px 0;font-size:14px}}
</style></head><body>
<h1>MonoSDF 비교: 평면 붙이기 O/X × 법선 O/X</h1>
<div class="sm">만든 시각 {time.strftime('%Y-%m-%d %H:%M')} · 121801 · 모두 v2 설정(미터 깊이 손실 0.5, 9만 반복, 같은 중심·크기)에서 표시한 것 하나만 바꿈 · 색 = 신경망 색 굽기(본 공간만, 같은 설정)</div>
<div class="note">한 번씩만 돌림 (n = 1, 시드 반복 없음). 작은 차이는 우연일 수 있습니다. 판단은 사람이 그림을 보고 합니다.</div>
<h2>그림 (같은 카메라 3개, 클릭하면 크게)</h2>
<table class="g"><tr><th class="r"></th><th>평면 붙이기 O</th><th>평면 붙이기 X</th></tr>
<tr><th class="r">법선 O<br><span class="sm">MoGe-2</span></th>{cell(g['v2'], '평면O · 법선O')}{cell(g['v5_noplane_normal'], '평면X · 법선O')}</tr>
<tr><th class="r">법선 X</th>{cell(g['v4_plane_nonormal'], '평면O · 법선X')}{cell(g['v3'], '평면X · 법선X')}</tr>
<tr><th class="r">법선 O<br><span class="sm">MoGe-3 vitg</span></th>{cell(g['v6_plane_moge3n'], '평면O · 법선 MoGe-3')}{cell(None, '')}</tr></table>
<h2>참고 숫자</h2>
<table class="n"><tr><th>판</th><th>평면</th><th>법선</th><th>상태</th><th>참고: 남긴 면 (본 공간 자르기 뒤)</th><th>참고: 열린 가장자리</th>
<th>참고: 바닥 중앙값<br><span class="sm">plane_v1 바닥 대비, + = 위</span></th><th>참고: 깊이 마스크 비율</th>
<th>참고: 학습 손실 (마지막 20줄 평균)<br><span class="sm">깊이 L1 m / 색 / eikonal / 법선 L1 / 법선 cos</span></th><th>파일</th></tr>
{''.join(rows)}</table>
{frag}
<div class="note sm">
· 사실: MonoSDF 의 색(RGB) 손실은 마스크를 쓰지 않습니다 (왜곡 보정 뒤 검은 테두리 화소도 뽑힘). 깊이·법선 손실만 마스크를 씁니다. 모든 판이 같아서 비교 조건은 같습니다.<br>
· 학습 붕괴 감시: 깊이 손실이 로그 3줄 연속 정확히 0 이면 (v3 1000 단계 시험에서 법선 없이 면이 사라진 일) 그 학습을 멈추고 새 가중치로 다시 시작합니다. 다시 시작한 횟수는 상태 칸에 적습니다. v3 본 학습은 붕괴하지 않았습니다 (시험 실행만 붕괴).<br>
· 깊이 손실은 판마다 자기 깊이 자료(평면 O = depth_pe2, 평면 X = depth_all_chk)와 비교한 값이라 평면 O/X 사이에서 같은 자로 잰 값이 아닙니다.<br>
· MonoSDF 는 법선 손실에도 깊이 마스크를 씁니다. 그래서 법선이 걸리는 픽셀 범위도 평면 O/X 에 따라 다릅니다 (마스크 비율 칸).<br>
· 바닥 중앙값 = s_monosdf_floor.py 를 본 공간 자르기 뒤 메시(bake/cull.ply)에 돌린 10 cm 칸 중앙값의 중앙값.<br>
· 카메라: cam0 = neural/v2_rgb.json, cam1·cam2 = 키프레임 444·348 자세 (ablation/cams/cams.json). MoGe-3 법선 = 12-06 저녁 새로 계산 (vitg, fp16, 같은 이미지·우리 Kr 의 fov_x), <a href="moge3_normals.html">moge3_normals.html</a>.<br>
· 각 판 GLB 는 <a href="mesh_compare.html">mesh_compare.html</a> 에서도 고를 수 있습니다.</div>
</body></html>"""
    (SITE / "ablation_2x2.html").write_text(html, encoding="utf-8")
    (A / "summary.json").write_text(json.dumps(dict(made=time.strftime("%F %T"), script=__file__, arms=I), indent=1, default=str))
    # mesh_compare MESHES
    mc = SITE / "mesh_compare.html"; bak = SITE / "mesh_compare.html.bak_20261206abl"
    if not bak.exists():
        shutil.copy2(mc, bak)
    t = mc.read_text(encoding="utf-8"); add = []
    for k, i in I.items():
        if i["name"] and i["glb"] and f"'{i['glb']}'" not in t:
            cu = i["cull"] or {}
            add.append(f" {{f:'{i['glb']}',n:'{i['name']}',flip:1,s:'참고: 남긴 면 {fmt(cu.get('faces_kept'))} ({fmt(cu.get('kept_pct'), '{}%')}) · 열린 가장자리 {fmt(cu.get('open_edges'))}'}},\n")
    if add:
        anchor = "n:'MonoSDF v2 신경망 색 (본 공간만, 꼭짓점 색)'"; p = t.index(anchor); p = t.index("\n", p) + 1
        mc.write_text(t[:p] + "".join(add) + t[p:], encoding="utf-8")
    print(time.strftime("%F %T"), "page ok; added to mesh_compare:", len(add))


if __name__ == "__main__":
    main()

#!/usr/bin/env python3
"""surface_20261205 task E: Korean results page site/surface_test.html from compare/{table,floor,photo}.json + s_page_conclusion.html
(conclusion text written by hand after reading the numbers) + s_page_info.json (per mesh: label, how made, glb, time).
python s_page.py COMPARE_DIR"""
import json, sys, time, shutil
from pathlib import Path

HERE = Path(__file__).resolve().parent; SITE = Path("/mnt/c/Users/a3162/scan3d_handoff/site"); SD = SITE / "surface"


def f(x, n=2):
    return "-" if x is None else f"{x:.{n}f}"


def main():
    cd = Path(sys.argv[1]); SD.mkdir(exist_ok=True)
    T = json.loads((cd / "table.json").read_text())["res"]; FL = json.loads((cd / "floor.json").read_text())["stats"]
    PH = json.loads((cd / "photo.json").read_text())["res"] if (cd / "photo.json").exists() else {}
    info = json.loads((HERE / "s_page_info.json").read_text()); concl = (HERE / "s_page_conclusion.html").read_text()
    for p in ["floor.png", "meshview.jpg"] + [x.name for x in cd.glob("photo_*.jpg")]:
        if (cd / p).exists():
            shutil.copy(cd / p, SD / p)
    rows = []
    for n, inf in info.items():
        if n not in T:
            continue
        t = T[n]; fl = t["planes"]["0_floor"]; ce = t["planes"]["1_ceiling"]; w = t["walls"]; ph = PH.get(n, {})
        link = f'<a href="mesh_walk.html?file={inf["glb"]}">걸어 보기</a>' if inf.get("glb") else "-"
        rows.append(f"<tr><td><b>{inf['label']}</b><br><small>{inf['how']}</small></td><td>{f(fl['area5cm_m2'])}</td><td>{f(fl['support_covered'] * 100, 1)}</td>"
                    f"<td>{f(FL.get(n, {}).get('floor_support_hole_share_2cm', None) and FL[n]['floor_support_hole_share_2cm'] * 100, 1)}</td>"
                    f"<td>{f(fl['area1cm_own_m2'])}</td><td>{f(fl['median_cm_own'], 2)}</td><td>{f(ce['area5cm_m2'])}</td><td>{f(w['area5cm_m2'])}</td>"
                    f"<td>{f(w['area1cm_own_m2'])}</td><td>{f(w['median_cm_own_mean'], 2)}</td><td>{f(ph.get('psnr_mean'), 1)} / {f(ph.get('ssim_mean'), 3)}</td>"
                    f"<td>{inf.get('time', '-')}</td><td>{link}</td></tr>")
    photos = "".join(f'<figure><img src="surface/{p.name}" style="width:100%"><figcaption>{p.stem[6:]} (왼쪽 사진, 오른쪽 메시)</figcaption></figure>'
                     for p in sorted(SD.glob("photo_*.jpg")))
    html = f"""<!doctype html><html lang="ko"><head><meta charset="utf-8"><meta name="viewport" content="width=device-width, initial-scale=1">
<title>표면 한꺼번에 맞추기 시험 (121801)</title>
<style>body{{font:15px/1.6 "Malgun Gothic",sans-serif;max-width:1250px;margin:20px auto;padding:0 14px;color:#222}}
table{{border-collapse:collapse;font-size:13px}}td,th{{border:1px solid #ccc;padding:4px 6px;text-align:right;vertical-align:top}}td:first-child{{text-align:left;max-width:260px}}
th{{background:#f2f2f2}}.box{{background:#f6f8fb;border-left:4px solid #4a7;padding:8px 14px;margin:10px 0}}small{{color:#666}}img{{border:1px solid #ddd}}</style></head><body>
<h1>표면을 한꺼번에 맞추는 방법 시험 — 녹화 121801 방</h1>
<p><small>만든 시각 {time.strftime('%F %T')} · 스크립트 scan3d/surface/ · 결과 scan3d/runs/surface_20261205/</small></p>
<div class="box">{concl}</div>
<h2>숫자 비교 (같은 자, 같은 데이터)</h2>
<p><small>평면 = c05pl 의 방 평면(planes_full.json, 바닥 1·천장 1·벽 4). <b>5 cm 넓이</b> = 평면 범위 안 10 cm 칸 중 메시가 평면에서 5 cm 안에 있는 칸 넓이 (클수록 구멍이 적음).
<b>관측영역 덮음</b> = FFS/BA 점이 바닥에 있던 10 cm 칸 중 메시가 덮은 비율. <b>2 cm 구멍</b> = 그 관측 영역을 2 cm 칸으로 봤을 때 빈 비율 (아래 그림 빨강).
<b>1 cm 평평 넓이 / 중앙 거리</b> = 메시마다 자기 평면을 다시 맞춘 뒤 그 평면 1 cm 안 넓이와 거리의 중앙값 (평평함). 사진 PSNR/SSIM = 질감 입힌 메시를 키프레임 13 장 위치에서 그려 사진과 비교
(모든 메시가 모든 사진을 썼으므로 '처음 보는 사진' 시험은 아님). MonoSDF 를 뺀 메시는 모두 같은 TSDF 설정(5 mm, 4 cm, 최대 5 m, 삼각형 150 만 개)으로 만들었고, MonoSDF 는 학습된 SDF 를 7.5 mm 격자에서 마칭 큐브로 꺼낸 뒤 키프레임에 보이는 면만 남기고 150 만 개로 줄인 것. 'PGSR 자체 TSDF' 는 빈 메시(삼각형 0 개)가 나와 표에서 뺐다.</small></p>
<table><tr><th>메시</th><th>바닥 5 cm 넓이 m²</th><th>바닥 관측영역 덮음 %</th><th>바닥 2 cm 구멍 %</th><th>바닥 1 cm 평평 m²</th><th>바닥 중앙 거리 cm</th>
<th>천장 5 cm m²</th><th>벽 4개 5 cm m²</th><th>벽 1 cm 평평 m²</th><th>벽 중앙 거리 cm (평균)</th><th>사진 PSNR / SSIM</th><th>걸린 시간</th><th>보기</th></tr>
{''.join(rows)}</table>
<h2>바닥 구멍 (위에서 본 바닥)</h2><p><small>파랑 = 메시가 바닥 5 cm 안에 있음 · 빨강 = 바닥을 본 곳(FFS/BA 점)인데 메시가 없음 = 구멍 · 흰색 = 원래 안 보인 곳(가구 밑 등)</small></p>
<img src="surface/floor.png" style="width:100%">
<h2>음영 비교 (같은 키프레임 위치, 사진 색 없이 면 방향만)</h2><img src="surface/meshview.jpg" style="width:100%">
<h2>사진과 비교한 예</h2>{photos}
<h2>방법과 설정</h2>{(HERE / 's_page_methods.html').read_text()}
</body></html>"""
    (SITE / "surface_test.html").write_text(html, encoding="utf-8"); print("written", SITE / "surface_test.html")


if __name__ == "__main__":
    main()

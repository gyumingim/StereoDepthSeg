"""Build site/sam31_preview.html (Korean) from sam31_preview/stats.json + video_run/video_stats.json. Copies JPGs (960 px, q85) to site/sam31_preview/.
  ~/scanner/sam3_venv/bin/python r_sam31_page.py"""
import json, cv2, numpy as np, html, time
from pathlib import Path
H0 = Path.home() / "scanner"
OUT = H0 / "StereoDepthSeg-gsmap/scan3d/runs/realism_20261129/sam31_preview"
DUMP = H0 / "StereoDepthSeg-gsmap/scan3d/runs/gsmap_20261125_121801_v2/ba_partners2/run/dump_ba"
SITE = Path("/mnt/c/Users/a3162/scan3d_handoff/site"); IMG = SITE / "sam31_preview"
s = json.load(open(OUT / "stats.json")); v = json.load(open(OUT / "video_run/video_stats.json"))
IMG.mkdir(exist_ok=True)
q = [cv2.IMWRITE_JPEG_QUALITY, 85]
for f in s["frames"]:
    i = f["kf"]; ov = cv2.imread(str(OUT / f"{i:05d}_overlay.jpg")); im = cv2.imread(str(DUMP / "img" / f"{i:05d}.png"))
    im = np.vstack([im, np.full((ov.shape[0] - im.shape[0], im.shape[1], 3), 32, np.uint8)])  # same height as overlay (legend strip)
    cv2.imwrite(str(IMG / f"{i:05d}_ov.jpg"), ov, q); cv2.imwrite(str(IMG / f"{i:05d}_rgb.jpg"), im, q)
for p in v["prompts"]:
    cv2.imwrite(str(IMG / f"strip_{p}.jpg"), cv2.imread(str(OUT / f"video_run/strip_{p}.jpg")), q)
P = s["prompts"]; n = len(s["frames"])
fr_with = {p: sum(p in f["counts"] for f in s["frames"]) for p in P}; inst = {p: sum(f["counts"].get(p, 0) for f in s["frames"]) for p in P}
def covs(p): return [f["cov"][p]["ffs_frac"] for f in s["frames"] if p in f["cov"]]
rows = "".join(f"<tr><td>{p}</td><td>{fr_with[p]}/{n}</td><td>{inst[p]}</td></tr>" for p in P)
covrow = ""
for p in ["wall", "floor", "ceiling"]:
    c = covs(p)
    covrow += (f"<tr><td>{p}</td><td>{len(c)}</td><td>{np.median(c):.0%}</td><td>{sum(x >= 0.3 for x in c)}</td><td>{sum(x == 0 for x in c)}</td></tr>" if c else f"<tr><td>{p}</td><td>0</td><td>-</td><td>-</td><td>-</td></tr>")
cards = ""
for f in s["frames"]:
    i = f["kf"]; cls = ", ".join(f"{k} {c}" for k, c in f["counts"].items()) or "없음"
    cv = " / ".join(f"{p} {d['ffs_frac']:.0%} (면적 {d['area_frac']:.0%})" for p, d in f["cov"].items()) or "벽·바닥·천장 없음"
    cards += f"""<figure class=card><img src="sam31_preview/{i:05d}_ov.jpg" data-ov="sam31_preview/{i:05d}_ov.jpg" data-rgb="sam31_preview/{i:05d}_rgb.jpg" loading=lazy alt="kf {i}">
<figcaption><b>kf {i}</b> · {f['sec']:.2f}s<br><span class=m>찾은 것:</span> {html.escape(cls)}<br><span class=m>FFS 깊이 있는 비율:</span> {cv}<br><span class=m>프레임 전체 FFS:</span> {f['ffs_frame_frac']:.0%}</figcaption></figure>\n"""
vrows = "".join(f"<tr><td>{p}</td><td>{d['n_ids_total']}</td><td>{d['n_ids_seen_all_frames']}</td><td>{d['sec']:.1f}s</td></tr>" for p, d in v["prompts"].items())
strips = "".join(f'<p class=m>{p}</p><img class=strip src="sam31_preview/strip_{p}.jpg" loading=lazy alt="{p}">' for p in v["prompts"])
wall_c = covs("wall"); floor_c = covs("floor")
page = f"""<!doctype html><html lang=ko><head><meta charset=utf-8><meta name=viewport content="width=device-width,initial-scale=1"><title>SAM 3.1 마스크 미리보기</title>
<style>
:root{{--bg:#fff;--fg:#1b1b1b;--mut:#666;--card:#f4f4f4;--bd:#ddd;--acc:#0a6}}
@media (prefers-color-scheme:dark){{:root{{--bg:#151515;--fg:#e8e8e8;--mut:#9a9a9a;--card:#222;--bd:#383838;--acc:#3c9}}}}
body{{background:var(--bg);color:var(--fg);font:15px/1.55 system-ui,"Malgun Gothic",sans-serif;margin:0 auto;max-width:1500px;padding:16px}}
h1{{font-size:22px;margin:4px 0}} h2{{font-size:18px;margin:26px 0 8px}} .m{{color:var(--mut)}}
.box{{background:var(--card);border:1px solid var(--bd);border-radius:8px;padding:12px 16px}}
table{{border-collapse:collapse;margin:6px 0}} td,th{{border:1px solid var(--bd);padding:3px 10px;text-align:left}}
.grid{{display:grid;grid-template-columns:repeat(auto-fill,minmax(440px,1fr));gap:12px}}
.card{{margin:0;background:var(--card);border:1px solid var(--bd);border-radius:8px;overflow:hidden}} .card img{{width:100%;display:block;cursor:pointer}}
figcaption{{padding:6px 10px;font-size:13px}} .strip{{width:100%;border-radius:6px}} button{{font:inherit;padding:6px 14px;border-radius:6px;border:1px solid var(--bd);background:var(--card);color:var(--fg);cursor:pointer}}
.tables{{display:flex;flex-wrap:wrap;gap:24px}} @media(max-width:500px){{.grid{{grid-template-columns:1fr}}}}
</style></head><body>
<h1>SAM 3.1 마스크 미리보기 — 녹화 121801</h1><p class=m>만든 시각 {time.strftime('%F %T')} · 입력 dump_ba/img 키프레임 960×540 · 체크포인트 sam3.1_multiplex.pt (로컬) · 신뢰도 기준 {s['thr']}</p>
<div class=box><b>결론 (눈으로 판단해 주세요)</b><ul>
<li><b>설치·동작: 됨.</b> 이미지 모드(프레임마다 독립)로 20장 × 12개 단어. 큰 것(벽·바닥·천장·문·책상·의자)은 경계가 깔끔해 보임. 작은 상자·선반 칸은 많이 잡히지만 일부 과다(선반 칸마다 따로 등) — 사용 가능해 보임 (추정, 사람 판단 필요).</li>
<li><b>VRAM:</b> 이미지 모드 최대 {s['peak_alloc_GB']} GB (예약 {s['peak_reserved_GB']} GB). 비디오(추적) 모드 최대 {v['peak_alloc_GB']} GB (예약 {v['peak_reserved_GB']} GB — 16 GB 카드에서 빠듯함).</li>
<li><b>속도:</b> 이미지 모드 프레임당 {s['sec_per_frame_12prompts']} s (12개 단어 모두, 이미지 특징은 1번만 계산). 모델 로드 {s['load_s']} s. 추적 모드 20프레임·단어 1개당 11–21 s.</li>
<li><b>추적(같은 물체 = 같은 번호):</b> 연속 키프레임 20장(kf {v['kfs'][0]}–{v['kfs'][-1]})에서 시험 — 아래 띠 그림. 바닥·모니터·주요 상자는 번호 유지.</li>
<li><b>벽 평면을 FFS로 맞추기:</b> 벽이 잡힌 {len(wall_c)}장 중 FFS 비율 중앙값 {np.median(wall_c):.0%}, 0 %인 장이 {sum(x == 0 for x in wall_c)}장 → 먼 벽은 FFS 깊이가 거의 없음. 바닥은 {len(floor_c)}장 중 중앙값 {np.median(floor_c):.0%}. <b>벽은 일부 프레임만 가능, 나머지는 다른 깊이(MoGe 등)나 여러 프레임 합치기가 필요할 것 (추정).</b></li>
</ul></div>
<div class=tables><div><h2>단어별 검출 (20장)</h2><table><tr><th>단어</th><th>잡힌 장 수</th><th>인스턴스 합</th></tr>{rows}</table></div>
<div><h2>벽·바닥·천장의 FFS 깊이 비율</h2><table><tr><th>종류</th><th>잡힌 장</th><th>중앙값</th><th>≥30 % 장</th><th>0 % 장</th></tr>{covrow}</table>
<p class=m>FFS = ffsonly_ba3/fused, F==1 이고 Z 유효인 픽셀. 비율 = 마스크 안에서 FFS 깊이가 있는 픽셀 비율.</p></div>
<div><h2>추적 모드 결과</h2><table><tr><th>단어</th><th>번호 수</th><th>20장 내내 유지</th><th>시간</th></tr>{vrows}</table>
<p class=m>방법: 0번 프레임에 단어 입력 → 앞으로 전파. 단어마다 세션 초기화.</p></div></div>
<h2>20장 (그림 클릭 = 원본/오버레이 전환)</h2><p><button id=all>전체 원본 ↔ 오버레이</button></p>
<div class=grid>{cards}</div>
<h2>추적 띠 그림 (4장 간격, 숫자 = 물체 번호)</h2>{strips}
<p class=m>스크립트: scan3d/realism/r_sam31_preview.py, r_sam31_video.py, r_sam31_page.py · 결과: runs/realism_20261129/sam31_preview/</p>
<script>
function t(i,toRgb){{const r=toRgb===undefined?i.src.indexOf('_ov.jpg')>=0:toRgb;i.src=r?i.dataset.rgb:i.dataset.ov}}
document.querySelectorAll('.card img').forEach(i=>i.onclick=()=>t(i));let st=false;
document.getElementById('all').onclick=()=>{{st=!st;document.querySelectorAll('.card img').forEach(i=>t(i,st))}};
</script></body></html>"""
open(SITE / "sam31_preview.html", "w", encoding="utf-8").write(page); print("ok", SITE / "sam31_preview.html")

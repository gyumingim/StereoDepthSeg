"""Builds site/view_compare.html from view_compare/{views,metrics,shots,phone}.json (called by gsm_walk2_compare.py page).
Blind A/B per view (Spark splats as the user sees them = 'sparkfade' vs textured mesh, order shuffled with a fixed seed), choice stored in
localStorage, summary + export text; reference row (true gsplat render, old viewer, new viewer, photo) with metrics."""
import html, json, time
import cv2
import numpy as np

LABEL = dict(true="원본 렌더 (gsplat 2DGS, 기준)", old="지금 뷰어 walk.html (GS3D, SH 0)", spark="새 뷰어 walk2 (Spark, 2D 원판, SH 3)",
             sparkfade="새 뷰어 walk2 기본 화면 (+ 경로 밖 흐리게)", spark3d="Spark, 납작 3DGS 로 그림", sparklite="Spark 휴대폰용 (40만, SH 1)",
             mesh="메시 (텍스처)", sparkdef="Spark 기본 설정 (반지름 정렬, 2.83σ)", gflat="gsplat 납작 3DGS SH 0 (옛 근사, 계산 값)", photo="실제 사진 (학습에 쓴 사진)")

CSS = """
:root{--bg:#f5f5f2;--fg:#1c1c1a;--mut:#66665f;--card:#fff;--line:#dcdcd5;--acc:#2f6fd6}
@media (prefers-color-scheme: dark){:root:not([data-theme="light"]){--bg:#141413;--fg:#ececea;--mut:#a2a29b;--card:#1f1f1e;--line:#3a3a37;--acc:#82b2ff}}
:root[data-theme="dark"]{--bg:#141413;--fg:#ececea;--mut:#a2a29b;--card:#1f1f1e;--line:#3a3a37;--acc:#82b2ff}
*{box-sizing:border-box} body{margin:0;background:var(--bg);color:var(--fg);font:15px/1.55 system-ui,"Malgun Gothic",sans-serif}
main{max-width:1240px;margin:0 auto;padding:18px 16px 60px} h1{font-size:22px;margin:0 0 6px} h2{font-size:16px;margin:0 0 8px} h2 small{color:var(--mut);font-weight:400}
p{margin:6px 0} .mut{color:var(--mut);font-size:13.5px}
.card{background:var(--card);border:1px solid var(--line);border-radius:12px;padding:12px;margin:14px 0}
.ab{display:grid;grid-template-columns:1fr 1fr;gap:8px} @media (max-width:760px){.ab{grid-template-columns:1fr}}
figure{margin:0} img{width:100%;display:block;border-radius:6px;background:#000} figcaption{font-size:13px;color:var(--mut);padding:3px 2px} figcaption span{font-size:12px}
.refs{display:grid;grid-template-columns:repeat(auto-fit,minmax(260px,1fr));gap:8px;margin-top:8px}
.q{margin:10px 0 4px;display:flex;flex-wrap:wrap;gap:8px;align-items:center}
.seg{display:inline-flex;border:1px solid var(--line);border-radius:18px;overflow:hidden}
.seg button{font:inherit;padding:6px 16px;border:0;background:transparent;color:var(--fg);cursor:pointer} .seg button.on{background:var(--acc);color:#fff}
table{border-collapse:collapse;width:100%;font-size:13.5px} td,th{border-bottom:1px solid var(--line);padding:5px 7px;text-align:right} td:first-child,th:first-child{text-align:left}
.tw{overflow-x:auto;max-width:100%} @media (max-width:600px){table{font-size:12px} td,th{padding:4px 3px}} main{overflow-wrap:anywhere} #sum{position:sticky;top:0;z-index:3} #sum b{font-size:18px}
textarea{width:100%;font:13px monospace;background:var(--bg);color:var(--fg);border:1px solid var(--line);border-radius:6px}
.rv{color:var(--acc)} button.plain{font:inherit;font-size:13px;padding:5px 12px;border-radius:16px;border:1px solid var(--line);background:transparent;color:var(--fg);cursor:pointer}
"""

JS = """
const KEY = 'view_compare_121801_v1'; let C = {};
try { C = JSON.parse(localStorage.getItem(KEY) || '{}'); } catch (e) {}
const segs = [...document.querySelectorAll('.seg')];
const pick = g => { const c = C[g.dataset.v]; return !c ? '-' : c === 'same' ? 'same' : ((c === 'A') === (g.dataset.a === 'S') ? 'splat' : 'mesh'); };
function draw() { let s = 0, m = 0, e = 0;
  for (const g of segs) { const c = C[g.dataset.v]; for (const b of g.children) b.classList.toggle('on', b.dataset.c === c);
    const p = pick(g); if (p === 'splat') s++; else if (p === 'mesh') m++; else if (p === 'same') e++; }
  const n = s + m + e; document.getElementById('cnt').textContent = n + ' / 12 고름';
  document.getElementById('res').textContent = `가우시안 ${s} · 메시 ${m} · 비슷함 ${e}` + (n === 12 ? (s >= 9 ? ' → 합격 (9 이상)' : ' → 불합격 (9 미만)') : '');
  document.getElementById('exp').value = 'view_compare_121801: ' + segs.map(g => g.dataset.v + '=' + pick(g)).join(' ') + ` | splat ${s} mesh ${m} same ${e}`; }
for (const g of segs) for (const b of g.children) b.onclick = () => { C[g.dataset.v] = b.dataset.c; try { localStorage.setItem(KEY, JSON.stringify(C)); } catch (e) {} draw(); };
document.getElementById('rev').onclick = () => document.querySelectorAll('.rv').forEach(x => x.textContent = '= ' + x.dataset.l);
document.getElementById('clr').onclick = () => { C = {}; try { localStorage.removeItem(KEY); } catch (e) {} draw(); };
draw();
"""


def page(VC):
    vj = json.load(open(VC / "views.json")); mj = json.load(open(VC / "metrics.json")); sj = json.load(open(VC / "shots.json"))
    (VC / "jpg").mkdir(exist_ok=True)
    for f in VC.glob("*_v[0-9][0-9].png"):
        cv2.imwrite(str(VC / "jpg" / (f.stem + ".jpg")), cv2.imread(str(f)), [cv2.IMWRITE_JPEG_QUALITY, 88])
    rng = np.random.default_rng(20261129); flip = {v["id"]: bool(rng.integers(2)) for v in vj["views"]}
    S = mj["summary"]
    order = [k for k in ("spark", "sparkfade", "sparkdef", "spark3d", "sparklite", "old", "gflat", "mesh") if k in S]
    def cell(va, key, k):
        x = S.get(va, {}).get(key)
        return "–" if not x else f"{x[k]:.2f}" if k == "psnr" else f"{x[k]:.3f}"
    rows = "".join(f"<tr><td>{LABEL[va]}</td>" + "".join(f"<td>{cell(va, key, k)}</td>" for key in ("vs_true_on", "vs_true_off") for k in ("psnr", "lpips"))
                   + "".join(f"<td>{cell(va, 'vs_photo_on', k)}</td>" for k in ("psnr", "lpips")) + "</tr>" for va in order)
    rows += f"<tr><td>{LABEL['true']}</td><td>–</td><td>–</td><td>–</td><td>–</td>" + "".join(f"<td>{cell('true', 'vs_photo_on', k)}</td>" for k in ("psnr", "lpips")) + "</tr>"
    MV = {r["id"]: r for r in mj["views"]}
    cards = []
    for v in vj["views"]:
        i = v["id"]; a, b = ("mesh", "sparkfade") if flip[i] else ("sparkfade", "mesh")
        where = "경로 위 (촬영 지점 그대로)" if v["kind"] == "on" else f"경로 옆 ({'오른' if v['side'] == 'right' else '왼'}쪽 30 cm + 20° 돌림)"
        ref = ["true", "old", "spark"] + (["photo"] if v["kind"] == "on" else [])
        def num(va):
            x = MV[i]["vs_true"].get(va)
            return f"원본 대비 PSNR {x['psnr']:.1f} dB · LPIPS {x['lpips']:.3f}" if x else ""
        refs = "".join(f'<figure><img loading="lazy" src="view_compare/jpg/{va}_{i}.jpg" alt=""><figcaption>{LABEL[va]}<br><span>{num(va)}</span></figcaption></figure>' for va in ref)
        cards.append(f'''<section class="card" id="{i}"><h2>{int(i[1:])} · {where} <small>키프레임 {v['kf']}</small></h2>
<div class="ab"><figure><img src="view_compare/jpg/{a}_{i}.jpg" alt="A"><figcaption>A <span class="rv" data-l="{LABEL[a]}"></span></figcaption></figure>
<figure><img src="view_compare/jpg/{b}_{i}.jpg" alt="B"><figcaption>B <span class="rv" data-l="{LABEL[b]}"></span></figcaption></figure></div>
<div class="q">어느 쪽이 더 자연스러운가? <span class="seg" data-v="{i}" data-a="{'M' if a == 'mesh' else 'S'}">
<button data-c="A">A</button><button data-c="same">비슷함</button><button data-c="B">B</button></span></div>
<details><summary>참고: 원본 렌더 · 지금 뷰어 · 새 뷰어{' · 사진' if v['kind'] == 'on' else ''}</summary><div class="refs">{refs}</div></details></section>''')
    phone = json.load(open(VC / "phone.json")) if (VC / "phone.json").exists() else None
    ptxt = "" if not phone else " · ".join(f"CPU {r['cpu_throttle']}배 느리게 {r['splat_ready_s']} 초" for r in phone["runs"])
    load = " · ".join(f"{k} {v['splat_ready_s']} 초" for k, v in sj["variants"].items() if k in ("old", "spark", "sparklite", "mesh"))
    H = f"""<!doctype html><html lang="ko"><head><meta charset="utf-8"><meta name="viewport" content="width=device-width,initial-scale=1">
<title>뷰어 비교 12 시점</title><link rel="icon" href="data:,"><style>{CSS}</style></head><body><main>
<h1>뷰어 비교 — 가우시안(새 뷰어) vs 메시, 12 시점</h1>
<p>각 시점에서 A·B 중 <b>더 자연스러운 쪽</b>을 고르세요. A·B 순서는 시점마다 섞었고, 무엇인지는 위 "정답 보기"로 엽니다. 합격선: 12 중 9 이상에서 가우시안.</p>
<p class="mut">1–6 = 경로 위 (촬영 지점 그대로), 7–12 = 같은 지점에서 30 cm 옆으로 + 20° 돌림 (사진 없음). 녹화 121801 하나뿐 (n = 1). 가우시안 = 새 뷰어 walk2.html 의 기본 화면 (Spark, 경로 밖 흐리게 켬).</p>
<div class="card" id="sum"><b id="cnt">0 / 12 고름</b> <span id="res" class="mut"></span>
 <button class="plain" id="rev">정답 보기</button> <button class="plain" id="clr">지우기</button>
 <details><summary class="mut">내보내기 (복사해서 보내 주세요)</summary><textarea id="exp" rows="2" readonly></textarea></details></div>
<div class="card"><h2>숫자: 원본 렌더(gsplat 2DGS)에 얼마나 가까운가</h2>
<p class="mut">PSNR 높을수록 · LPIPS 낮을수록 원본에 가까움. 원본 대비 = 화면 전체 960×540. 사진 대비 = 경로 위 6 시점, 유효 화소만 (학습에 쓴 사진이라 후하게 나옴).
PSNR 0.3 dB 미만 차이는 "같음".</p>
<div class="tw"><table><tr><th></th><th colspan="2">원본 대비 · 경로 위 6</th><th colspan="2">원본 대비 · 경로 옆 6</th><th colspan="2">사진 대비 · 경로 위 6</th></tr>
<tr><th></th><th>PSNR</th><th>LPIPS</th><th>PSNR</th><th>LPIPS</th><th>PSNR</th><th>LPIPS</th></tr>{rows}</table></div>
<p class="mut">가우시안 불러오기 (이 PC, 헤드리스, 로컬 서버): {html.escape(load)}. 휴대폰 화면 시험 (40만 점, 8 MB): {html.escape(ptxt)}.</p></div>
{''.join(cards)}
<p class="mut">만든 때 {time.strftime('%F %T')} · 입력 {html.escape(vj['gaussians'])} · 시점 규칙: {html.escape(vj['rule'])} · 숫자 view_compare/metrics.json, 캡처 기록 view_compare/shots.json</p>
</main><script>{JS}</script></body></html>"""
    (VC.parent / "view_compare.html").write_text(H, encoding="utf-8")
    print("page", VC.parent / "view_compare.html", "flip", flip)

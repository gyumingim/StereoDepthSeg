#!/usr/bin/env python3
"""realism_20261129: build site/realism_progress.html from runs/realism_20261129/cycles.json (+ copies the 12-view sheets).
cycles.json = {"updated", "summary_ko", "baseline_ko", "noise_ko", "cycles": [{"id","change_ko","gate_ko","numbers_ko","fable_a","fable_b",
"decision","thumbs" (path or null), "base_thumbs" (path or null), "links": [[label, href]]}], "next_ko": [..]}
"""
import html, json, shutil, time
from pathlib import Path

R = Path.home() / "scanner/StereoDepthSeg-gsmap/scan3d/runs/realism_20261129"
SITE = Path("/mnt/c/Users/a3162/scan3d_handoff/site"); IMG = SITE / "realism"; IMG.mkdir(exist_ok=True)
e = html.escape


def img(p, name):
    if not p:
        return ""
    p = Path(p)
    if not p.exists():
        return "<span class=dim>(그림 없음)</span>"
    shutil.copy(p, IMG / name)
    return f'<a href="realism/{name}"><img src="realism/{name}?t={int(time.time())}" alt="{e(name)}" loading="lazy"></a>'


def main():
    d = json.loads((R / "cycles.json").read_text())
    rows, cards = [], []
    for c in d["cycles"]:
        dec = c.get("decision", "")
        cls = "pass" if dec.startswith("PASS") else ("fail" if dec.startswith("FAIL") else "pend")
        rows.append(f"<tr><td>{e(c['id'])}</td><td>{e(c['change_ko'])}</td><td>{e(c.get('numbers_ko',''))}</td>"
                    f"<td>{e(c.get('fable_a',''))}</td><td>{e(c.get('fable_b',''))}</td><td class={cls}>{e(dec)}</td></tr>")
        links = " · ".join(f'<a href="{e(h)}">{e(l)}</a>' for l, h in c.get("links", []))
        th = img(c.get("thumbs"), f"{c['id']}_thumbs.jpg"); bt = img(c.get("base_thumbs"), f"{c['id']}_base_thumbs.jpg")
        pics = f"<div class=pair><figure>{bt}<figcaption>기준(전)</figcaption></figure><figure>{th}<figcaption>{e(c['id'])}(후)</figcaption></figure></div>" if (th or bt) else ""
        cards.append(f"<section class=card><h3>{e(c['id'])} — {e(c['change_ko'])}</h3><p><b>합격선:</b> {e(c.get('gate_ko',''))}</p>"
                     f"<p><b>결과:</b> {e(c.get('numbers_ko',''))}</p><p><b>판정:</b> <span class={cls}>{e(dec)}</span></p>"
                     f"<p><b>Fable 숫자 검사:</b> {e(c.get('fable_a',''))}<br><b>Fable 방향 검사:</b> {e(c.get('fable_b',''))}</p>{pics}<p>{links}</p></section>")
    nxt = "".join(f"<li>{e(x)}</li>" for x in d.get("next_ko", []))
    page = f"""<!doctype html><html lang=ko><head><meta charset=utf-8><meta name=viewport content="width=device-width,initial-scale=1">
<title>사실감 개선 진행</title><style>
:root{{--bg:#fafaf8;--fg:#1d1d1b;--dim:#6b6b66;--card:#fff;--line:#e2e2dc;--pass:#1f7a3a;--fail:#b3261e;--pend:#8a6d00}}
@media (prefers-color-scheme:dark){{:root{{--bg:#171716;--fg:#ececea;--dim:#a3a39c;--card:#22221f;--line:#3a3a35;--pass:#5cc27a;--fail:#ff8a80;--pend:#e0c050}}}}
body{{background:var(--bg);color:var(--fg);font:15px/1.55 system-ui,sans-serif;margin:0 auto;max-width:1100px;padding:16px}}
table{{border-collapse:collapse;width:100%;font-size:13px}}td,th{{border:1px solid var(--line);padding:5px 7px;vertical-align:top;text-align:left}}
.tw{{overflow-x:auto}}.card{{background:var(--card);border:1px solid var(--line);border-radius:8px;padding:10px 14px;margin:12px 0}}
.pass{{color:var(--pass);font-weight:600}}.fail{{color:var(--fail);font-weight:600}}.pend{{color:var(--pend)}}.dim{{color:var(--dim)}}
.pair{{display:flex;gap:8px;flex-wrap:wrap}}figure{{margin:0;flex:1 1 320px}}img{{width:100%;height:auto;border-radius:4px}}figcaption{{color:var(--dim);font-size:12px}}
a{{color:inherit}}</style></head><body>
<h1>사실감 개선 루프 (121801)</h1><p class=dim>갱신 {e(d.get('updated',''))} · 녹화 1 개(n=1), 갈래마다 씨앗 1 개 · 추정은 "추정"</p>
<section class=card><h2>지금 결론</h2><p>{e(d.get('summary_ko',''))}</p><p><b>현재 기준:</b> {e(d.get('baseline_ko',''))}</p>
<p><b>잡음 바닥:</b> {e(d.get('noise_ko',''))}</p><p><a href="view_compare.html">전/후 비교 고르기 (view_compare)</a> · <a href="walk2.html">Spark 둘러보기 (walk2)</a></p></section>
<h2>사이클 표</h2><div class=tw><table><tr><th>사이클</th><th>바꾼 것</th><th>숫자</th><th>Fable 숫자</th><th>Fable 방향</th><th>판정</th></tr>{''.join(rows)}</table></div>
<h2>다음</h2><ul>{nxt}</ul><h2>사이클별 자세히</h2>{''.join(cards)}
<p class=dim>자(고정): 빼 둔 사진 161 장 LPIPS/PSNR + 고정 시점 12 개. 기록: runs/realism_20261129/progress.md</p></body></html>"""
    (SITE / "realism_progress.html").write_text(page, encoding="utf-8"); print("ok")


if __name__ == "__main__":
    main()

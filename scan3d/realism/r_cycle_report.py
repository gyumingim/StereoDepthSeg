#!/usr/bin/env python3
"""realism_20261129 per-cycle report (11-30 orchestrator v4): site/cycle_<cNN>.html from a small spec json.
  python r_cycle_report.py SPEC.json
SPEC = {"cycle": "c00", "title_ko", "conclusion_ko" (one paragraph, shown first), "change_ko", "gate_ko",
        "verdicts": ["runs/.../cNN/verdict_X.json", ...], "views": [["기준 base_s0", "path/views_dir"], ["후보 X", "path/views_dir"]],
        "fable_a_ko", "fable_b_ko", "best_ko", "next_ko": [..], "caveats_ko": [..]}
Side views = v07..v12 (6 off-path 30 cm / 20 deg viewpoints of ruler/views.json); on-path v01..v06 are linked below them.
"""
import html, json, shutil, sys, time
from pathlib import Path

SC = Path(__file__).resolve().parent.parent
SITE = Path("/mnt/c/Users/a3162/scan3d_handoff/site"); e = html.escape
sdf = lambda s: "-" if s is None else f"{s:.3g}"  # noqa: E731
VK = {"better": "좋아짐", "worse": "나빠짐", "same": "같음", "record": "기록만", "n/a": "-"}


def main():
    sp = json.loads(Path(sys.argv[1]).read_text()); cyc = sp["cycle"]
    img_dir = SITE / "realism" / cyc; img_dir.mkdir(parents=True, exist_ok=True)
    vt = []
    for vp in sp.get("verdicts", []):
        v = json.loads((SC / vp).read_text() if not Path(vp).is_absolute() else Path(vp).read_text())
        rows = "".join(f"<tr><td>{e(r['metric'])}</td><td>{r['ref']:.5g}</td><td>{r['cand']:.5g}</td><td>{r['diff']:+.4g}</td>"
                       f"<td>{sdf(r['seed_sd'])}</td>"
                       f"<td class={r['verdict'].replace('/', '')}>{VK.get(r['verdict'], r['verdict'])}</td></tr>" for r in v["rows"])
        vt.append(f"<h3>{e(v['name'])} vs {e(v['ref'])} (씨앗 {v['n_seeds']}개, 규칙: 차이 &gt; 3×씨앗 SD)</h3>"
                  f"<p>숫자만으로 승격: <b>{'예' if v['promote_by_numbers'] else '아니오'}</b> <span class=dim>(만든 시각 {e(v['made'])})</span></p>"
                  f"<table><tr><th>지표</th><th>기준</th><th>후보</th><th>차이</th><th>씨앗 SD</th><th>판정</th></tr>{rows}</table>")
    for t in sp.get("tables", []):  # 11-30 v5: free tables {"title", "header": [..], "rows": [[..]]}
        vt.append(f"<h3>{e(t['title'])}</h3><table><tr>" + "".join(f"<th>{e(str(h))}</th>" for h in t["header"]) + "</tr>"
                  + "".join("<tr>" + "".join(f"<td>{e(str(c))}</td>" for c in r) + "</tr>" for r in t["rows"]) + "</table>")
    extra = ""
    for label, ip in sp.get("images", []):  # 11-30 v5: [label, path] figures
        ip = SC / ip if not Path(ip).is_absolute() else Path(ip)
        if ip.exists():
            shutil.copy(ip, img_dir / ip.name)
            extra += f'<figure><a href="realism/{cyc}/{ip.name}"><img style="max-width:100%" src="realism/{cyc}/{ip.name}?t={int(time.time())}" alt="{e(label)}"></a><figcaption>{e(label)}</figcaption></figure>'
    cols = []
    for label, d in sp.get("views", []):
        d = SC / d if not Path(d).is_absolute() else Path(d); tag = d.name
        figs = []
        for i in range(1, 13):
            src = d / f"v{i:02d}.png"
            if src.exists():
                jpg = img_dir / f"{tag}_v{i:02d}.png"; shutil.copy(src, jpg)
            figs.append(f'<a href="realism/{cyc}/{tag}_v{i:02d}.png"><img loading=lazy src="realism/{cyc}/{tag}_v{i:02d}.png?t={int(time.time())}" alt="{e(label)} v{i:02d}"></a>'
                        if src.exists() else "<span class=dim>(없음)</span>")
        cols.append((label, figs))
    side = ""
    if cols:
        hdr = "".join(f"<th>{e(l)}</th>" for l, _ in cols)
        for rng, name in ((range(6, 12), "옆 시점 (경로에서 30 cm 옆, 20° 돌림) — 사실감이 가장 잘 드러나는 곳"), (range(0, 6), "경로 위 시점")):
            body = "".join(f"<tr><td>v{i + 1:02d}</td>" + "".join(f"<td>{f[i]}</td>" for _, f in cols) + "</tr>" for i in rng)
            side += f"<h3>{name}</h3><table class=views><tr><th></th>{hdr}</tr>{body}</table>"
    li = lambda xs: "".join(f"<li>{e(x)}</li>" for x in xs)  # noqa: E731
    page = f"""<!doctype html><html lang=ko><head><meta charset=utf-8><meta name=viewport content="width=device-width,initial-scale=1">
<title>사이클 {e(cyc)} 보고</title><style>
:root{{--bg:#fff;--fg:#1a1a1a;--dim:#666;--line:#ddd;--good:#0a7a33;--bad:#b3261e;--card:#f6f6f4}}
@media (prefers-color-scheme:dark){{:root:not([data-theme=light]){{--bg:#151515;--fg:#eee;--dim:#999;--line:#333;--good:#5cd38a;--bad:#ff8a80;--card:#1f1f1f}}}}
:root[data-theme=dark]{{--bg:#151515;--fg:#eee;--dim:#999;--line:#333;--good:#5cd38a;--bad:#ff8a80;--card:#1f1f1f}}
body{{background:var(--bg);color:var(--fg);font:15px/1.55 system-ui,sans-serif;margin:0 auto;max-width:1100px;padding:16px}}
h1{{font-size:1.4em}} .concl{{background:var(--card);border-left:4px solid var(--good);padding:12px 14px;font-size:1.05em}}
table{{border-collapse:collapse;width:100%;margin:8px 0;font-size:.92em}} td,th{{border:1px solid var(--line);padding:4px 6px;text-align:left;vertical-align:top}}
.better{{color:var(--good);font-weight:600}} .worse{{color:var(--bad);font-weight:600}} .dim{{color:var(--dim)}}
.views img{{width:100%;max-width:360px;display:block}} .scroll{{overflow-x:auto}} .box{{background:var(--card);padding:10px 12px;margin:8px 0}}
</style></head><body>
<p><a href="realism_progress.html">← 전체 진행</a></p>
<h1>사이클 {e(cyc)} — {e(sp.get('title_ko', ''))}</h1>
<div class=concl><b>결론:</b> {e(sp['conclusion_ko'])}</div>
<p><b>바꾼 것 하나:</b> {e(sp.get('change_ko', ''))}<br><b>합격선 (실행 전에 적음):</b> {e(sp.get('gate_ko', ''))}</p>
<h2>숫자 (고정 자 v2)</h2><div class=scroll>{''.join(vt) or '<p class=dim>판정 없음</p>'}</div>
<h2>그림</h2><div class=scroll>{extra}{side or ('' if extra else '<p class=dim>그림 없음</p>')}</div>
<h2>독립 검사 (Fable, 읽기 전용)</h2><div class=box><b>숫자 ↔ 파일 대조:</b> {e(sp.get('fable_a_ko', ''))}</div>
<div class=box><b>방향 / 메타인지 검사:</b> {e(sp.get('fable_b_ko', ''))}</div>
<h2>현재 최고</h2><p>{e(sp.get('best_ko', ''))}</p>
<h2>다음</h2><ul>{li(sp.get('next_ko', []))}</ul>
{('<h2>주의 · 가정</h2><ul>' + li(sp['caveats_ko']) + '</ul>') if sp.get('caveats_ko') else ''}
<p class=dim>만든 시각 {time.strftime('%F %T')} · 입력 {e(sys.argv[1])}</p></body></html>"""
    out = SITE / f"cycle_{cyc}.html"; out.write_text(page, encoding="utf-8"); print(out)


if __name__ == "__main__":
    main()

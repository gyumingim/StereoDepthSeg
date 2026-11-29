#!/usr/bin/env python3
"""compo: copy GLB + images to the site and write compo_result.html (Korean) from the json results only.
usage: c9_page.py SITE_DIR(linux path) VERDICT_JSON"""
import json, shutil, sys
from pathlib import Path

from common import OUT

SITE = Path(sys.argv[1]); V = json.loads(Path(sys.argv[2]).read_text())


def esc(s):
    return str(s).replace("&", "&amp;").replace("<", "&lt;").replace(">", "&gt;")


def main():
    d = SITE / "compo"; d.mkdir(exist_ok=True)
    shutil.copy(OUT / "tex_121801_compo.glb", SITE / "tex_121801_compo.glb")
    shutil.copy(OUT / "tex_121801_compo_s1.glb", SITE / "tex_121801_compo_s1.glb")
    for p in (OUT / "judge").glob("side_*.jpg"):
        shutil.copy(p, d / p.name)
    for n in ("seg/sheet.jpg", "seg2/sheet.jpg", "obj/gen_sheet.jpg"):
        shutil.copy(OUT / n, d / n.replace("/", "_"))
    rows = "".join(f"<tr><td>{esc(r[0])}</td><td>{esc(r[1])}</td><td>{esc(r[2])}</td><td class='{'ok' if r[3] == '통과' else ('bad' if r[3] == '실패' else '')}'>{esc(r[3])}</td></tr>" for r in V["gate_rows"])
    orows = "".join("<tr>" + "".join(f"<td>{esc(c)}</td>" for c in r) + "</tr>" for r in V["obj_rows"])
    sides = "".join(f"<figure><img src='compo/{p.name}' loading='lazy'><figcaption>kf {p.stem.split('_')[1]} · 왼쪽 사진 | 가운데 지금 메시 | 오른쪽 compo</figcaption></figure>"
                    for p in sorted((d).glob("side_*.jpg")) if "_s1" not in p.name)
    fails = "".join(f"<li>{esc(x)}</li>" for x in V["fails"]); unver = "".join(f"<li>{esc(x)}</li>" for x in V["unverified"])
    html = f"""<!doctype html><html lang="ko"><head><meta charset="utf-8"><meta name="viewport" content="width=device-width,initial-scale=1">
<title>물체별 복원 결과</title><style>
:root{{--bg:#fff;--fg:#1a1a1a;--mut:#666;--line:#ddd;--ok:#0a7d32;--bad:#b3261e;--card:#f6f6f4}}
@media (prefers-color-scheme:dark){{:root{{--bg:#151515;--fg:#eee;--mut:#aaa;--line:#333;--ok:#5fd48a;--bad:#ff8a80;--card:#1f1f1f}}}}
body{{margin:0;background:var(--bg);color:var(--fg);font:15px/1.6 system-ui,"Malgun Gothic",sans-serif}}
main{{max-width:1100px;margin:0 auto;padding:16px}}h1{{font-size:22px}}h2{{font-size:18px;margin-top:28px}}
.box{{background:var(--card);border-radius:8px;padding:12px 16px}}table{{border-collapse:collapse;width:100%;font-size:13px}}
td,th{{border-bottom:1px solid var(--line);padding:5px 6px;text-align:left;vertical-align:top}}.ok{{color:var(--ok);font-weight:600}}.bad{{color:var(--bad);font-weight:600}}
.wrap{{overflow-x:auto}}img{{max-width:100%;border-radius:4px}}figure{{margin:12px 0}}figcaption{{color:var(--mut);font-size:13px}}small{{color:var(--mut)}}
</style></head><body><main>
<h1>물체마다 따로 만든 메시 — 첫 시험 (121801 책상 구역)</h1>
<div class="box"><b>결론:</b> {esc(V['conclusion'])}</div>
<p><a href="tex.html?m=121801_compo">3D로 보기 (compo seed 0)</a> · <a href="tex.html?m=121801_compo_s1">seed 1 (생성 멀티탭)</a> · <a href="tex.html?m=121801_ffsonly2_tex">지금 메시</a> · 합격선은 돌리기 전에 정함 (GATE.md, 커밋 {esc(V['gate_commit'])}). 녹화 1개, 실행 1번 (생성 seed 0, seed 1 은 뒤집힘만 확인).</p>
<h2>합격선 표</h2><div class="wrap"><table><tr><th>항목</th><th>기준</th><th>결과</th><th>판정</th></tr>{rows}</table></div>
<h2>사진 · 지금 메시 · compo</h2>{sides}
<h2>물체별</h2><div class="wrap"><table><tr>{''.join(f'<th>{esc(h)}</th>' for h in V['obj_head'])}</tr>{orows}</table></div>
<p><small>a = 독립 깊이(gold FFS) 점 → 메시 거리, b = 보이는 메시 면 → 측정 점, 빈공간 = 측정면보다 2 cm 넘게 앞에 있는 메시 비율. 크기는 우리 깊이와의 일치만 (줄자 없음).</small></p>
<h2>안 된 것</h2><ul>{fails}</ul>
<h2>확인 안 된 것 / 주의</h2><ul>{unver}</ul>
<h2>중간 그림</h2><figure><img src="compo/seg_sheet.jpg" loading="lazy"><figcaption>분할 1회차 (G1 판정용, 클릭 1개)</figcaption></figure>
<figure><img src="compo/seg2_sheet.jpg" loading="lazy"><figcaption>분할 2회차 (첫 장에만 점 추가, 이후 단계용)</figcaption></figure>
<figure><img src="compo/obj_gen_sheet.jpg" loading="lazy"><figcaption>TRELLIS 생성 모양 (seed 0 두 방향, seed 1 두 방향)</figcaption></figure>
<p><small>만든 시각 {esc(V['made'])} · 결과 파일: {esc(V['files'])}</small></p>
</main></body></html>"""
    (SITE / "compo_result.html").write_text(html, encoding="utf-8"); print("ok")


if __name__ == "__main__":
    main()

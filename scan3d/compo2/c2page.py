#!/usr/bin/env python3
"""compo2: copy GLBs + side images to the site and write compo2_result.html (Korean) from verdict_numbers.json + text.json.
usage: c2page.py SITE_DIR(linux path)"""
import json, shutil, sys
from pathlib import Path

from c2common import OUT2

SITE = Path(sys.argv[1]); N = json.loads((OUT2 / "verdict_numbers.json").read_text()); TX = json.loads((OUT2 / "text.json").read_text())


def esc(s):
    return str(s).replace("&", "&amp;").replace("<", "&lt;").replace(">", "&gt;")


def f(x, d=2):
    return "-" if x is None else (f"{x:+.{d}f}" if isinstance(x, float) else str(x))


def cm(o):
    return "-" if not o or "median_cm" not in o else f"{o['median_cm']:.2f} / {o['p90_cm']:.2f}"


def main():
    d = SITE / "compo2"; d.mkdir(exist_ok=True)
    for t, dst in (("final", "121801_compo2"), ("m1v2_all", "121801_compo2_m1"), ("m2_all", "121801_compo2_m2"), ("m3_s0_all", "121801_compo2_m3"), ("Btx", "121801_compo2_base")):
        shutil.copy(OUT2 / f"tex_121801_compo2_{t}.glb", SITE / f"tex_{dst}.glb")
    sides = sorted((OUT2 / "judge").glob("side_*.jpg"))
    for p in sides:
        shutil.copy(p, d / p.name)
    A = N["arms"]
    def g3cell(g):
        p = g["psnr_common"]; return f"{p['diff']:+.2f} dB (se {p['se']:.2f}), 빈칸 포함 {g['union']['diff']:+.2f} dB, 덮인 비율 {g['hit']['diff'] * 100:+.1f} %p"
    rows = ""
    for a, v in A.items():
        g2 = f"{v['non_hard_accepted']}/8 채택" + (f" ({', '.join(v['accepted'])})" if v["accepted"] else "")
        rows += (f"<tr><td>{esc(v['label'])}</td><td class='{'ok' if v['g2_pass'] else 'bad'}'>{esc(g2)}</td>"
                 f"<td class='{'ok' if v['g3_acc']['g3']['pass'] else 'bad'}'>{esc(g3cell(v['g3_acc']))}</td>"
                 f"<td>{esc(g3cell(v['g3_all']))}</td><td class='{'ok' if v['arm_pass'] else 'bad'}'>{'통과' if v['arm_pass'] else '실패'}</td></tr>")
    fin = N["final"]
    rows += (f"<tr><td>최종 121801_compo2 (물체마다 가장 좋은 채택 결과)</td><td>{sum(1 for o in N['objects'] if o['choice'] != 'scan' and not o['hard'])}/8</td>"
             f"<td class='{'ok' if fin['g3']['g3']['pass'] else 'bad'}'>{esc(g3cell(fin['g3']))}</td><td>-</td><td>-</td></tr>")
    ar = ["m1", "m1v2", "m2", "m3_s0"]
    oh = ["물체", "독립 깊이 점", "지금 스캔 조각 a 중앙/p90 cm", "M1 v1 a", "M1 v2 a / b / c", "M2 (도형) a / b / c", "M3 a / b / c", "최종 선택"]
    orows = ""
    for o in N["objects"]:
        def abc(a):
            x = o[a]
            if not x["built"]:
                return "만들 수 없음"
            s = f"{cm(x['a'])} / {x['b'].get('median_cm', '-')} / {'-' if x['c'] is None else f'{x[chr(99)] * 100:.1f} %'}"
            return ("<b class='ok'>채택</b> " if x["accept"] else "") + esc(s)
        orows += (f"<tr><td>{esc(o['ko'])}</td><td>{o['n_gold']}</td><td>{('<b class=ok>통과</b> ' if o['scan']['accept'] else '') + esc(cm(o['scan']['a']))}</td>"
                  f"<td>{abc('m1')}</td><td>{abc('m1v2')}</td><td>{abc('m2')} {esc('(' + str(o['m2_shape']) + ')') if o['m2_shape'] else ''}</td><td>{abc('m3_s0')}</td>"
                  f"<td>{esc({'scan': '스캔 조각 유지', 'm1v2': 'M1 v2', 'm1': 'M1 v1', 'm2': 'M2', 'm3_s0': 'M3'}[o['choice']])}</td></tr>")
    sh = "".join(f"<figure><img src='compo2/{p.name}' loading='lazy'><figcaption>보류 프레임 {p.stem.split('_')[1]} · 사진 | 지금 메시 | M1 v2 | M2 | M3 (각 방법으로 만든 물체 전부 넣은 판)</figcaption></figure>" for p in sides)
    li = lambda xs: "".join(f"<li>{esc(x)}</li>" for x in xs)  # noqa: E731
    html = f"""<!doctype html><html lang="ko"><head><meta charset="utf-8"><meta name="viewport" content="width=device-width,initial-scale=1">
<title>물체별 복원 2차</title><style>
:root{{--bg:#fff;--fg:#1a1a1a;--mut:#666;--line:#ddd;--ok:#0a7d32;--bad:#b3261e;--card:#f6f6f4}}
@media (prefers-color-scheme:dark){{:root:not([data-theme=light]){{--bg:#151515;--fg:#eee;--mut:#aaa;--line:#333;--ok:#5fd48a;--bad:#ff8a80;--card:#1f1f1f}}}}
body{{margin:0;background:var(--bg);color:var(--fg);font:15px/1.6 system-ui,"Malgun Gothic",sans-serif}}
main{{max-width:1150px;margin:0 auto;padding:16px}}h1{{font-size:22px}}h2{{font-size:18px;margin-top:28px}}
.box{{background:var(--card);border-radius:8px;padding:12px 16px}}table{{border-collapse:collapse;width:100%;font-size:13px}}
td,th{{border-bottom:1px solid var(--line);padding:5px 6px;text-align:left;vertical-align:top}}.ok{{color:var(--ok);font-weight:600}}.bad{{color:var(--bad);font-weight:600}}
.wrap{{overflow-x:auto}}img{{max-width:100%;border-radius:4px}}figure{{margin:12px 0}}figcaption{{color:var(--mut);font-size:13px}}small{{color:var(--mut)}}
</style></head><body><main>
<h1>물체별 복원 2차 — 생성 대신 측정 (121801 책상 구역)</h1>
<div class="box"><b>결론:</b> {esc(TX['conclusion'])}</div>
<p><a href="tex.html?m=121801_compo2">3D로 보기: 최종</a> · <a href="tex.html?m=121801_compo2_m1">M1 v2 전부</a> · <a href="tex.html?m=121801_compo2_m2">M2 전부</a> · <a href="tex.html?m=121801_compo2_m3">M3 전부</a> · <a href="tex.html?m=121801_compo2_base">지금 메시 (같은 텍스처 방식)</a> · <a href="compo_result.html">1차 결과</a><br>
<small>합격선은 돌리기 전에 정함 (GATE.md, 커밋 {esc(TX['gate_commits'])}). 녹화 1개, 실행 1번 (n=1). M1·M2 는 결정적, M3 는 seed 0 으로 판정하고 seed 1 은 뒤집힘만 확인 (뒤집힌 물체: {esc(', '.join(N['m3_seed_flips']) or '없음')}).</small></p>
<h2>방법별 합격선</h2><div class="wrap"><table><tr><th>방법</th><th>G2 모양 (8개 중 60 % = 5개 이상)</th><th>G3 사진 (보류 {N['n_frames']['partner']}장, 채택 물체만 바꾼 판 vs 지금 메시 같은 텍스처)</th><th>참고: 만든 물체 전부 넣은 판</th><th>판정</th></tr>{rows}</table></div>
<p><small>G1 (분할 8/10, 여유 0) 과 G4 (평면) 는 1차와 같은 분할·평면을 다시 써서 그대로 가져옴. G3 기준: PSNR(공통) 차이 ≥ −0.5 dB 이고 ≥ −2·se, 덮인 비율 −1 %p 이내, 빈칸=검정 PSNR ≥ −0.5 dB. 비교 기준 "지금 메시"는 텍스처를 같은 방법으로 다시 입힌 판 (텍스처 방식이 섞이지 않게). {esc(TX['g3_note'])}</small></p>
<h2>사진 | 지금 메시 | M1 | M2 | M3</h2>{sh}
<h2>물체별 (a 독립 깊이→메시 중앙/p90 cm · b 보이는 면→측정 중앙 cm · c 빈공간 침범)</h2><div class="wrap"><table><tr>{''.join(f'<th>{esc(h)}</th>' for h in oh)}</tr>{orows}</table></div>
<p><small>채택 = 독립 깊이 점 300개 이상, a 중앙 ≤ 1.0 cm·p90 ≤ 3.0 cm, b ≤ 1.0 cm, c ≤ 5 %. 독립 깊이 점이 300개 미만이면 "잴 수 없음" → 채택 불가 (의자·케이블·기름통·가방·오른쪽 프린터). 그래서 G2 를 통과하려면 잴 수 있는 5개가 모두 채택돼야 함.</small></p>
<h2>각 방법이 잘하는 것 · 못하는 것</h2><ul>{li(TX['goodbad'])}</ul>
<h2>안 된 것</h2><ul>{li(TX['fails'])}</ul>
<h2>확인 안 된 것 / 주의</h2><ul>{li(TX['unverified'])}</ul>
<p><small>만든 시각 {esc(N['made'])} · 결과 파일: WSL ~/scanner/StereoDepthSeg-gsmap/scan3d/runs/compo2_20261129/ (verdict_numbers.json, obj/score_*.json, judge/photo2.json) · 코드 scan3d/compo2/</small></p>
</main></body></html>"""
    (SITE / "compo2_result.html").write_text(html, encoding="utf-8"); print("ok")


if __name__ == "__main__":
    main()

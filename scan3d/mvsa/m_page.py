#!/usr/bin/env python3
"""mvsa_20261205 Korean page site/mvsa_test.html from runs/mvsa_20261205/{metrics.json, mesh/flatness.json, mesh/holes.json, ...}.
Viewer = the c05pl_mesh.html three.js viewer (three@0.160.0 pinned, same code). Conclusion text is in CONCL (written after reading the numbers).
  python m_page.py
"""
import json, re, sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent))
from m_common import *  # noqa

CONCL = Path(__file__).resolve().parent / "page_conclusion.html"


def pct(x, d=1):
    return "–" if x is None else f"{x * 100:.{d}f} %"


def main():
    J = json.loads((OUT / "metrics.json").read_text()); Rz = J["results"]; M = J["methods"]
    NM = dict(FFS="FFS (스테레오)", MOGE="MoGe 채움 (c05b3r)", MVSA="<b>MVSAnywhere</b>", DA3="DA3-LARGE (포즈 입력)")
    mm = J["mvsa_meta"]; dm = J["da3_meta"] or {}
    allm = json.loads((OUT / "depth_all/meta.json").read_text()) if (OUT / "depth_all/meta.json").exists() else None

    def row(label, f, note=""):
        return "<tr><td>" + label + "</td>" + "".join(f"<td>{f(Rz[m])}</td>" for m in M) + f"<td class=n>{note}</td></tr>"

    def ba(sub, key="ba_own"):
        def g(r):
            v = r[key][sub]
            return "–" if not v.get("n") or v.get("median") is None or v["median"] != v["median"] else f"{v['median'] * 100:.2f} / {v['p90'] * 100:.1f} %<br><span class=n>n {v['n']:,}</span>"
        return g

    def cv(sub):
        def g(r):
            v = r["crossview"][sub]
            return "–" if not v.get("n") else f"{v['median'] * 100:.2f} / {v['p90'] * 100:.1f} %"
        return g

    def fl(cls, sub):
        def g(r):
            v = r["flatness"][cls][sub]
            return "–" if not v.get("n") else f"{v['median_cm']:.2f} cm · {v['within_2cm'] * 100:.0f} %<br><span class=n>RMS {v['rms_cm']:.1f}</span>"
        return g
    T = ["<table><tr><th>지표 (테스트 30 장)</th>" + "".join(f"<th>{NM[m]}</th>" for m in M) + "<th>설명</th></tr>"]
    T.append("<tr><th colspan=9 class=s>(a) BA2 희소점과의 깊이 오차: 중앙값 / 90 % (작을수록 좋음)</th></tr>")
    T.append(row("FFS 빈 곳, 각자 깊이 있는 곳", ba("ffs_empty"), "BA2 점은 대부분 FFS 빈 곳에 있음"))
    T.append(row("FFS 빈 곳, <b>모든 방법이 깊이 있는 같은 화소</b>", ba("ffs_empty", "ba_common"), "공정 비교 (같은 점)"))
    T.append(row("전체 BA2 점, 각자 깊이 있는 곳", ba("all"), "FFS 는 자기 화소에 걸린 760 점뿐"))
    T.append(row("벽 ∩ FFS 빈 곳, 같은 화소", ba("wall_ffs_empty", "ba_common"), "흰 벽: 점이 55 개뿐 → 판정 불가"))
    T.append(row("벽 ∩ FFS 빈 곳, 각자", ba("wall_ffs_empty"), "MVSA/DA3 꼬리 큼: 벽 마스크 안 앞쪽 가는 물체(드릴·드론 다리) 가장자리"))
    T.append("<tr><th colspan=9 class=s>(b) 커버리지 (클수록 좋음)</th></tr>")
    T.append(row("깊이 있는 화소", lambda r: pct(r["coverage"]["cov"]), "MVSA 는 자체 신뢰도 출력이 없음 → 아래 '교차 확인'"))
    T.append(row("SAM 벽 안 깊이 있는 화소", lambda r: pct(r["coverage"]["cov_wall"]), ""))
    T.append(row("교차 확인 통과 (이웃 4 장 중 ≥ 2 장과 3 % 안)", lambda r: pct(r["coverage"]["checked"]), "같은 규칙을 모든 방법에"))
    T.append(row("교차 확인 통과, 벽 안", lambda r: pct(r["coverage"]["checked_wall"]), ""))
    T.append(row("교차 확인 통과, FFS 빈 곳", lambda r: pct(r["coverage"]["checked_ffs_empty"]), ""))
    T.append("<tr><th colspan=9 class=s>(c) 이웃 시점과의 불일치 (BA2 포즈로 옮겨 비교): 중앙값 / 90 %</th></tr>")
    T.append(row("각자 깊이 있는 곳", cv("all"), "FFS 는 쉬운 곳만 있어서 작게 나옴"))
    T.append(row("<b>모든 방법이 깊이 있는 같은 화소</b>", cv("common"), "DA3 는 한 창(9 장)에서 같이 추정 → 유리"))
    T.append(row("FFS 빈 곳", cv("ffs_empty"), ""))
    T.append("<tr><th colspan=9 class=s>(d) 평평함: room1 평면까지 거리 중앙값 · 2 cm 안 비율 (같은 화소)</th></tr>")
    T.append(row("벽, 같은 화소", fl("wall", "common"), "평면은 FFS+BA 로 맞춘 것 → FFS 쪽에 유리"))
    T.append(row("벽 ∩ FFS 빈 곳, 같은 화소", fl("wall", "common_ffs_empty"), "흰 벽 경우"))
    T.append(row("벽, 각자 (MVSA 는 벽 98 %)", fl("wall", "all"), "꼬리: 평면 배정이 틀린 듯한 장면 포함 (추정)"))
    T.append(row("바닥, 같은 화소", fl("floor", "common"), ""))
    T.append("<tr><th colspan=9 class=s>(e) 가장자리 '날린 화소' 비율 (작을수록 좋음)</th></tr>")
    T.append(row("FFS 깊이 경계 띠 (c05p 규칙)", lambda r: pct(r["flying_e1"]), "FFS·MoGe 는 띠 대부분이 FFS 자신"))
    T.append(row("자기 경계에서 중간 깊이 (자체 규칙)", lambda r: pct(r["flying_e2"]), ""))
    T.append("</table>")
    figs = json.loads((OUT / "figs/figs.json").read_text())
    F = "".join(f'<figure><img src="mvsa/{f}" loading="lazy"><figcaption>kf {k}</figcaption></figure>' for k, f in zip(figs["frames"], figs["files"]))
    # mesh tables
    mesh_html = "<p class=n>메시는 아직 만드는 중입니다.</p>"; fj = OUT / "mesh/flatness_all.json"; hj = OUT / "mesh/holes_all.json"; aj = OUT / "mesh/flatarea_all.json"
    if fj.exists() and hj.exists() and aj.exists():
        fr = json.loads(fj.read_text())["res"]; hr = json.loads(hj.read_text())["res"]; ar = json.loads(aj.read_text())["res"]
        def nm(k):
            return ("c05pl (FFS+평면)" if "c05pl_tsdf" in k else "c05b3r (FFS+MoGe)" if "c05b3r" in k else "MVSA 교차확인" if "mvsa_chk" in k
                    else "MVSA 전부 (확인 없음)" if "mvsa_raw" in k else "FFS + MVSA 채움")
        keys = list(ar.keys()); fk = {Path(k).name: k for k in fr}; hk = {Path(k).name: k for k in hr}
        planes = list(ar[keys[0]]["planes"].keys()); KO = dict(floor="바닥", ceiling="천장", wall="벽")
        h = ["<h3>평평함과 덮인 넓이 (표면을 넓이 고르게 300 만 점 뽑아 측정)</h3><table><tr><th>평면</th>" + "".join(f"<th>{nm(k)}</th>" for k in keys) + "</tr>"]
        for p in planes:
            pid, kind = p.split("_"); cells = []
            for k in keys:
                x = ar[k]["planes"][p]
                cells.append(f"<td>{x['median_cm']:.1f} cm · 1 cm 안 {x['within_1cm'] * 100:.0f} %<br><span class=n>10 cm 안 {x['area_10cm_m2']:.1f} m² / 1 cm 안 {x['area_1cm_m2']:.1f} m²</span></td>" if x["median_cm"] is not None else "<td>–</td>")
            h.append(f"<tr><td>{KO[kind]} {pid}</td>" + "".join(cells) + "</tr>")
        h.append("<tr><td>전체 표면 넓이</td>" + "".join(f"<td>{ar[k]['total_area_m2']:.0f} m²</td>" for k in keys) + "</tr>")
        h.append("<tr><td>열린 가장자리 (구멍 둘레)</td>" + "".join(f"<td>{hr[hk[Path(k).name]]['boundary_edge_m']:,.0f} m</td>" for k in keys) + "</tr></table>")
        h.append("<p class=n>첫 줄 = 평면 범위 안·평면에서 10 cm 안 표면의 평면 거리 중앙값과 1 cm 안 비율 (작을수록·클수록 평평). 둘째 줄 = 그 넓이 (클수록 구멍이 적음). "
                 "평면(planes_full.json)은 FFS/BA 점으로 맞춘 것이고 c05pl 은 그 평면 자체로 채운 깊이라서 c05pl 에 유리합니다 → 공정한 비교 상대는 c05b3r. "
                 "꼭짓점 기준(c05pl_mesh.html 규칙)은 MVSA 메시가 33.7 M → 1.5 M 삼각형으로 더 많이 줄여져(c05pl 17.5 M) 평평한 곳 꼭짓점이 적어 비교가 왜곡되므로 아래 작은 표로만 둡니다.</p>")
        h.append("<details><summary>꼭짓점 기준 RMS (c05pl_mesh.html 과 같은 규칙)</summary><table><tr><th>평면</th>" + "".join(f"<th>{nm(k)}</th>" for k in keys) + "</tr>")
        for p in planes:
            pid, kind = p.split("_"); h.append(f"<tr><td>{KO[kind]} {pid}</td>" + "".join(
                (lambda x: f"<td>{x['rms_cm']:.2f} cm · 1 cm 안 {x['within_1cm'] * 100:.0f} % (n {x['n_vert']:,})</td>" if x["rms_cm"] is not None else "<td>–</td>")(fr[fk[Path(k).name]][p]) for k in keys) + "</tr>")
        h.append("</table></details>")
        mesh_html = "".join(h)
    tmpl = (SITE / "c05pl_mesh.html").read_text(encoding="utf-8")
    head = tmpl.split("<body>")[0]; head = re.sub(r"<title>.*?</title>", "<title>MVSAnywhere 시험 (121801)</title>", head)
    head = head.replace("</style>", "figure{margin:0 0 14px}figure img{width:100%;border:1px solid var(--line)}figcaption{color:var(--mut);font-size:12px}"
                        "th.s{text-align:left;background:transparent;color:var(--acc)} .n{color:var(--mut);font-size:12px} td{vertical-align:top}"
                        ".cell{height:min(58vh,520px)}</style>")
    script = tmpl[tmpl.index('<script type="module">'):]
    script = script.replace("const files = ['c05pl/c05pl_tex.glb', 'c05pl/c05b3r_tex.glb', 'c05pl/c05pl_planes_only.glb'];",
                            "const files = ['c05pl/c05pl_tex.glb', 'mvsa/mvsa_chk.glb', 'mvsa/hyb.glb'];")
    concl = CONCL.read_text(encoding="utf-8") if CONCL.exists() else "<p>(결론 작성 중)</p>"
    spd = (f"MVSA: 960×544 (원본 960×540 아래 4 줄 덧댐), 기준 1 장 + 원본 7 장, <b>{mm['s_per_frame_median']:.2f} 초/장</b>, 최대 VRAM {mm['gpu_max_alloc_gb']} GB "
           f"(예약 {mm['gpu_max_reserved_gb']} GB), fp32, RTX 5080. "
           + (f"전체 {allm['n']} 장: {allm['runtime_s'] / 60:.1f} 분 (불러오기 포함). " if allm else "")
           + (f"DA3-LARGE: 504×280, 9 장 창 하나 {dm.get('s_per_window_median')} 초 (장당 {dm.get('s_per_view')} 초), 최대 VRAM {dm.get('gpu_max_alloc_gb')} GB." if dm else ""))
    body = f"""<body>
<header><h1>MVSAnywhere 로 깊이 바꿔 보기 — 121801 시험</h1>
<div class=mut>2026-12-05 · 같은 BA2 포즈·내부값 · 같은 30 장 · 연구용(비상업) 라이선스 모델 (MVSAnywhere = Niantic 비상업, DA3-LARGE = CC BY-NC)</div></header>
<section><h2>결론</h2>{concl}</section>
<section><h2>숫자 (테스트 30 장: 경로 전체에 고르게 26 장 + 흰 벽 장면 kf 625·1618·819·3299)</h2>{''.join(T)}
<p class=n>속도: {spd}</p>
<p class=n>원본 시점 고르기: 앞뒤 30 키프레임 안, 광축 각 35° 미만, 기선 3 cm–1 m, |log(기선/20 cm)| + 각/20° 가 작은 순서로 7 장 (서로 3 cm 이상 떨어진 것). 키프레임 사이 프레임은 BA2 포즈가 없어서 쓰지 않음.</p></section>
<section><h2>흰 벽 장면 비교</h2>{F}</section>
<section style="max-width:none;padding:0"><h2 style="padding:0 16px">메시 비교 (같은 TSDF 5 mm · 같은 텍스처 굽기, 깊이만 다름)</h2>
<div id="bar"><button id="wf">와이어프레임 켜기</button><button id="sync">시점 같이 움직이기: 켬</button><button id="reset">시점 처음으로</button>
<span class=mut>드래그 = 돌리기 · 오른쪽 드래그 = 옮기기 · 휠 = 확대</span></div>
<div id="grid"><div class="cell"><div class="t">c05pl (지금 기준: FFS + 평면 채움)</div><div class="m">불러오는 중…</div></div>
<div class="cell"><div class="t">MVSAnywhere 만 (교차 확인 통과 깊이)</div><div class="m">불러오는 중…</div></div>
<div class="cell"><div class="t">FFS + MVSA 채움 (FFS 빈 곳만 MVSA)</div><div class="m">불러오는 중…</div></div></div>
<p class=n style="padding:0 16px">텍스처: c05pl 은 8192 아틀라스, MVSA 두 개는 GLB 를 80 MB 아래로 두려고 7168 로 줄이고 JPEG 품질을 88 → 85 (MVSA) / 82 (FFS+MVSA) 로 다시 저장 (그 외 같은 gsm_texture3 설정). GLB 는 각 80 MB 안팎이라 처음 열 때 느립니다.</p>
<p style="padding:0 16px"><img src="mvsa/meshview.jpg" style="width:100%;max-width:1400px"><br><span class=n>같은 키프레임 시점에서 본 메시 표면 (회색 음영 = 면 방향, 검정 = 메시 없음).</span></p></section>
<section>{mesh_html}</section>
<section><h2>주의할 점 (정직하게)</h2><ul>
<li>BA2 점은 BA2 포즈를 만든 바로 그 점입니다. MVSA·DA3 는 BA2 포즈를 입력으로 받으므로 이 비교에서 조금 유리할 수 있습니다 (추정).</li>
<li>BA2 희소점(w5/sparse)은 거의 다 FFS 빈 곳에 있습니다. FFS 자신의 BA 오차는 760 점뿐이라 FFS 와의 직접 비교는 약합니다.</li>
<li>흰 벽 ∩ FFS 빈 곳의 BA 점은 공통 화소 55 개뿐 → 이 칸으로는 이긴다/진다를 말할 수 없습니다. 벽 마스크 안에 앞쪽 물체(드릴, 드론 다리)가 섞여 MVSA/DA3 의 꼬리 오차를 키웁니다 (그림으로 확인, kf 1057·1982·2147).</li>
<li>평평함의 기준 평면(room1)은 FFS+BA 점으로 맞춘 것이라 FFS·MoGe 쪽에 유리합니다. 몇 장면(kf 1736·1982)은 MVSA·DA3·MoGe 가 함께 평면에서 45 cm 넘게 떨어져 평면 배정 자체가 틀렸을 가능성이 큽니다 (추정).</li>
<li>MVSA 는 자체 신뢰도를 내지 않습니다. 커버리지 '교차 확인'은 우리가 만든 규칙이며 (c) 와 같은 검사를 쓰므로 둘은 독립이 아닙니다.</li>
<li>MVSA 는 물체 가장자리에서 앞뒤 깊이를 섞는 '날린 화소'가 FFS 보다 많습니다 (e). 메시에서는 교차 확인과 TSDF min_obs 2 가 일부를 걸러 줍니다.</li>
<li>DA3 는 한 창(9 장) 안에서 같이 추정하므로 (c) 이웃 일치에서 유리합니다. 그래도 BA 오차·평평함은 MVSA 보다 나쁩니다.</li>
<li>메시 입력(TSDF)에는 왜곡 보정 테두리 마스크(vm)를 적용하지 않았습니다 (지표 계산에는 적용). 교차확인 깊이의 약 1 % 가 그 테두리 화소입니다 (kf 625 기준, 독립 검사). c05pl 메시는 fused 깊이 그대로 썼으므로 조건이 완전히 같지는 않습니다.</li>
<li>반복 1 회 (결정적 추론). 해상도 비교: 768×432 로 줄이면 BA 오차 중앙값 1.43 % (960×544 는 0.85 %) → 원본 해상도 사용.</li>
<li>모델 출력은 같은 조건의 MoGe(c05b3r)와 달리 FFS 에 맞춰 보정하지 않았습니다 (BA2 포즈만으로 미터 단위가 맞음: 30 장 각각 FFS 화소에서 MVSA/FFS 중앙 비율 0.997–1.044, 중앙 1.002).</li>
</ul></section>
"""
    (SITE / "mvsa_test.html").write_text(head + body + script, encoding="utf-8"); print("wrote", SITE / "mvsa_test.html")


if __name__ == "__main__":
    main()

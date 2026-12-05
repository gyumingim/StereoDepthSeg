#!/usr/bin/env python3
"""mvsa plane_v1: build the top section of site/mvsa_test.html (backup first: mvsa_test.bak_<time>.html) from the plane_v1 result files,
and add a 4th mesh cell (mvsa/mvsa_plane.glb) to the existing viewer. Idempotent (replaces the block between the plane_v1 markers).
Conclusion text lives in p_page_conclusion.html (hand-written from the numbers below).  python p_page.py"""
import json, re, shutil, time
from pathlib import Path

S = Path(__file__).resolve().parent.parent; R = S / "runs/mvsa_20261205"; P = R / "plane_v1"; SITE = Path("/mnt/c/Users/a3162/scan3d_handoff/site")
PAGE = SITE / "mvsa_test.html"; A, B = "<!-- plane_v1 start -->", "<!-- plane_v1 end -->"
J = lambda p: json.loads(Path(p).read_text())


def pc(x, d=1):
    return "–" if x is None else f"{x * 100:.{d}f} %"


def main():
    met = J(P / "met2/metrics.json")["results"]; abl = J(P / "met_abl/metrics.json")["results"]; abl["MVSAP2"] = met["MVSAP2"]; pl = J(P / "planes.json"); sn = J(P / "depth_pe2/meta.json")
    r1 = J(S / "runs/room1_20261204/surfaces.json"); v1 = J(P / "room1/surfaces.json"); g8 = J(P / "room1_g8/surfaces.json"); sc = J(P / "room1/segscatter.json")["res"]
    ho = J(P / "mesh2/holes.json")["res"]; fa = J(P / "mesh2/flatarea.json")["res"]; mf = J(P / "mesh2/meshflat.json")["res"]; sba = J(P / "snapba.json")["res_percent"]
    M = [("FFS", "FFS (스테레오)"), ("MOGE", "MoGe 채움 (c05b3r)"), ("MVSA", "MVSA 원본"), ("MVSAP", "새 v1"), ("MVSAP2", "<b>새 v2 (최종)</b>")]
    def row(name, f, note=""):
        return "<tr><td>" + name + "</td>" + "".join(f"<td>{f(met[m])}</td>" for m, _ in M) + f"<td class=n>{note}</td></tr>"
    ba = lambda k: (lambda r: "–" if r["ba_own"][k].get("n", 0) == 0 else f"{r['ba_own'][k]['median'] * 100:.2f} / {r['ba_own'][k]['p90'] * 100:.1f} %<br><span class=n>{r['ba_own'][k]['n']:,} 점</span>")
    bac = lambda k: (lambda r: "–" if r["ba_common"][k].get("n", 0) == 0 else f"{r['ba_common'][k]['median'] * 100:.2f} / {r['ba_common'][k]['p90'] * 100:.1f} %<br><span class=n>{r['ba_common'][k]['n']:,} 점</span>")
    fl = lambda c, k="common": (lambda r: "–" if r["flatness"][c][k].get("n", 0) == 0 else f"{r['flatness'][c][k]['median_cm']:.2f} cm · 2 cm 안 {r['flatness'][c][k]['within_2cm'] * 100:.0f} %")
    rows = [
        "<tr><th colspan=7 class=s>(a) BA2 희소점과의 깊이 오차: 중앙값 / 90 % (작을수록 좋음)</th></tr>",
        row("FFS 빈 곳 (각자 깊이 있는 화소)", ba("ffs_empty")), row("FFS 빈 곳 (MoGe·MVSA·새 방법 공통 화소)", bac("ffs_empty"), "같은 점끼리 비교"),
        row("전체", ba("all")), row("흰 벽 ∩ FFS 빈 곳", ba("wall_ffs_empty"), "점 수가 적어 판정 불가"),
        "<tr><th colspan=7 class=s>(b) 덮는 비율 (클수록 좋음)</th></tr>",
        row("깊이 있는 화소", lambda r: pc(r["coverage"]["cov"])), row("벽 마스크 안", lambda r: pc(r["coverage"]["cov_wall"])),
        row("이웃 2 장 이상과 3 % 안 (교차 확인)", lambda r: pc(r["coverage"]["checked"])),
        "<tr><th colspan=7 class=s>(c) 이웃 시점 일치: 중앙값 / 90 % (작을수록 좋음)</th></tr>",
        row("전체", lambda r: f"{r['crossview']['all']['median'] * 100:.2f} / {r['crossview']['all']['p90'] * 100:.1f} %"),
        "<tr><th colspan=7 class=s>(d) 평평함: room1 평면(FFS+BA 로 맞춘 것)까지 거리 중앙값 · 2 cm 안 비율</th></tr>",
        row("벽 (각자 화소)", fl("wall", "all")), row("벽 (공통 화소)", fl("wall")), row("바닥 (공통)", fl("floor")), row("천장 (공통)", fl("ceiling"), "천장은 MVSA 로 다시 맞춘 면이 room1 면과 1.4 cm 어긋나 불리"),
        "<tr><th colspan=7 class=s>(e) 가장자리 '날린 화소' 비율 (작을수록 좋음)</th></tr>",
        row("c05p 규칙 (FFS 가장자리 띠)", lambda r: pc(r["flying_e1"])), row("자기 규칙 (자기 깊이 가장자리)", lambda r: pc(r["flying_e2"])),
    ]
    T1 = "<table><tr><th>지표 (테스트 30 장)</th>" + "".join(f"<th>{n}</th>" for _, n in M) + "<th>설명</th></tr>" + "".join(rows) + "</table>"
    AM = [("MVSA", "MVSA 원본"), ("SNAP", "+ 면 붙이기만"), ("SNAPEDGE", "+ SAM 가장자리"), ("MVSAP", "+ 교차확인 버림 (면 밖만) = v1"), ("MVSAP2", "+ 면 뒤 버림 · 교차확인 전체 = v2")]
    ar = [("BA 오차 FFS 빈 곳 중앙 / 90 %", lambda r: f"{r['ba_own']['ffs_empty']['median'] * 100:.2f} / {r['ba_own']['ffs_empty']['p90'] * 100:.1f} %"),
          ("덮는 비율", lambda r: pc(r["coverage"]["cov"])), ("이웃 일치 중앙 / 90 %", lambda r: f"{r['crossview']['all']['median'] * 100:.2f} / {r['crossview']['all']['p90'] * 100:.1f} %"),
          ("벽 평평함 (각자 화소)", fl("wall", "all")), ("날린 화소 c05p 규칙", lambda r: pc(r["flying_e1"])), ("날린 화소 자기 규칙", lambda r: pc(r["flying_e2"]))]
    T2 = "<table><tr><th>단계별 (같은 30 장)</th>" + "".join(f"<th>{n}</th>" for _, n in AM) + "</tr>" + "".join(
        "<tr><td>" + nm + "</td>" + "".join(f"<td>{f(abl[m])}</td>" for m, _ in AM) + "</tr>" for nm, f in ar) + "</table>"
    # planes
    w = lambda s: sum(1 for r in s["surfaces"] if r["type"] in ("wall", "door"))
    rms = lambda s: sorted(r["rms_cm"] for r in s["surfaces"])[len(s["surfaces"]) // 2]
    su = pl["support"]
    T3 = ("<table><tr><th>면 묶기</th><th>면 수 (벽·문)</th><th>면 RMS 중앙값</th><th>넓이 합</th><th>설명</th></tr>"
          f"<tr><td>room1 (FFS+BA2, 기존)</td><td>{r1['n_surfaces']} ({w(r1)})</td><td>{rms(r1):.2f} cm</td><td>{r1['totals']['area_m2']:.0f} m²</td><td class=n>3° / 3 cm</td></tr>"
          f"<tr><td>MVSA 로 같은 방법 그대로</td><td>{v1['n_surfaces']} ({w(v1)})</td><td>{rms(v1):.2f} cm</td><td>{v1['totals']['area_m2']:.0f} m²</td><td class=n>3° / 3 cm — 같은 벽이 여러 조각으로 갈라짐</td></tr>"
          f"<tr><td>MVSA, 묶음 기준 8° / 8 cm 로 풀어도</td><td>{g8['n_surfaces']} ({w(g8)})</td><td>{rms(g8):.2f} cm</td><td>{g8['totals']['area_m2']:.0f} m²</td><td class=n>여전히 갈라짐</td></tr>"
          f"<tr><td><b>room1 면을 MVSA 점으로 다시 맞춤 (사용)</b></td><td>{len(pl['surfaces'])} ({su['walls_surfaces_total']})</td><td>{sorted(r['mvsa_rms3_cm_refit'] for r in pl['surfaces'])[len(pl['surfaces']) // 2]:.2f} cm<br><span class=n>MVSA 점, 3 cm 안</span></td><td>–</td>"
          f"<td class=n>{sum(r['refit_used'] for r in pl['surfaces'])} 개 면은 다시 맞춘 값, {sum(not r['refit_used'] for r in pl['surfaces'])} 개는 5° / 8 cm 넘게 바뀌어 원래 면 유지</td></tr></table>"
          f"<p class=n>SAM 벽·문 조각 {su['wall_segs']} 개 중 자기 점으로 면을 얻은 조각: FFS {su['before_own_plane_wall_segs']} → MVSA {su['after_own_plane_wall_segs']}. "
          f"조각별 MVSA 면은 room1 면과 기울기 차 중앙값 {sc['mvsa']['wall_ang_med']}° (FFS 조각은 {sc['ffs']['wall_ang_med']}°), 거리 차 중앙값 {sc['mvsa']['off_med_cm']} cm (FFS {sc['ffs']['off_med_cm']} cm) — "
          f"장마다 MVSA 깊이가 조금씩 휘어 있어서 3° / 3 cm 기준으로는 같은 벽이 하나로 안 묶입니다. 그래서 room1 면(SAM 이 고른 조각 묶음)은 그대로 두고, 여러 장의 MVSA 점을 모아 면 위치만 다시 맞췄습니다. "
          f"면이 없던 벽 조각 중 {su['new_members']} 개가 기존 면에 새로 붙음 (벽 넓이 기준 면 배정 {su['before_assigned_wall_px_share'] * 100:.0f} → {su['after_assigned_wall_px_share'] * 100:.0f} %).</p>")
    sh = sn["share_of_raw_valid"]
    T4 = (f"<p>원래 MVSA 깊이 화소 기준 (494 장): 면에 붙임 <b>{sh['snapped'] * 100:.1f} %</b> (면 조각 안에서 시험한 화소의 {sh['snapped'] / (sh['snapped'] + sh['planar_far'] + sh['drop_behind_plane']) * 100:.0f} %), "
          f"면에서 멀어 그대로 둠 {sh['planar_far'] * 100:.1f} % (앞에 진짜 물체), 가장자리 띠에서 그대로 {(sh['edge_kept'] + sh['edge_kept_noE']) * 100:.1f} %, "
          f"가장자리 재배정 {sh['edge_reassigned'] * 100:.1f} %, 섞여서 버림 {sh['drop_mixed'] * 100:.2f} %, 교차 확인 실패로 버림 {sh['drop_xview'] * 100:.1f} %, 왜곡 보정 테두리 버림 {sh['drop_vm'] * 100:.1f} %.</p>")
    # mesh
    MS = [("c05pl", "c05pl (FFS+면)", S / "runs/realism_20261129/c05pl/mesh/c05pl_tsdf.ply"), ("chk", "MVSA 교차확인", R / "mesh/mvsa_chk_tsdf.ply"),
          ("raw", "MVSA 전부", R / "mesh/mvsa_raw_tsdf.ply"), ("v1", "새 v1", P / "mesh/mvsa_plane_tsdf.ply"), ("v2", "<b>새 v2 (최종)</b>", P / "mesh2/mvsa_plane2_tsdf.ply")]
    def key(d, p):
        for k in d:
            if Path(k).resolve() == Path(p).resolve():
                return d[k]
    pids = list(key(fa, MS[0][2])["planes"].keys())
    mrows = []
    for pid in pids:
        cells = []
        for _, _, p in MS:
            f = key(fa, p)["planes"][pid]; h = key(ho, p)["planes"][pid]
            g = key(mf, p)["planes"][pid]
            own = f"<br><span class=n>자기 면 기준 {g['median_cm']} cm · 1 cm 안 {g['within_1cm'] * 100:.0f} % (c05pl 면과 {g['offset_vs_c05pl_cm']:+.1f} cm, {g['angle_deg']}°)</span>" if g else ""
            cells.append(f"{f['median_cm'] if f['median_cm'] is not None else '–'} cm · 1 cm 안 {f['within_1cm'] * 100 if f['within_1cm'] is not None else 0:.0f} %<br><span class=n>5 cm 안 칸 {h['area_m2']} m² · 지지칸 {h['support_covered'] * 100:.0f} %</span>{own}")
        mrows.append(f"<tr><td>{pid}</td>" + "".join(f"<td>{c}</td>" for c in cells) + "</tr>")
    tot = []
    for _, _, p in MS:
        f = key(fa, p); h = key(ho, p); a10 = sum(v["area_10cm_m2"] for v in f["planes"].values()); a1 = sum(v["area_1cm_m2"] for v in f["planes"].values())
        tot.append(f"<b>5 cm 안 칸 {sum(v['area_m2'] for v in h['planes'].values()):.1f} m²</b><br>1 cm 안 {a1:.1f} / 10 cm 안 {a10:.1f} m² ({a1 / max(a10, 1e-9) * 100:.0f} %)<br><span class=n>전체 표면 {f['total_area_m2']} m², 열린 가장자리 {h['boundary_edge_m']} m</span>")
    T5 = ("<table><tr><th>평면 (c05pl planes_full)</th>" + "".join(f"<th>{n}</th>" for _, n, _ in MS) + "</tr>" + "".join(mrows) +
          "<tr><td><b>합계</b></td>" + "".join(f"<td>{t}</td>" for t in tot) + "</tr></table>")
    concl = (Path(__file__).resolve().parent / "p_page_conclusion.html").read_text()
    figs = "".join(f'<figure><img src="mvsa/pfig_{k:05d}.jpg" loading="lazy"><figcaption>{c}</figcaption></figure>' for k, c in
                   [(625, "흰 벽 kf 625"), (1618, "흰 벽 kf 1618"), (819, "흰 벽 kf 819"), (1057, "가는 물체 kf 1057 (드릴, 확대)"), (1982, "가는 물체 kf 1982 (드론 다리, 확대)")])
    html = (f"{A}\n<section><h2>새 시험 (2026-12-05 밤): MVSA + 면 붙이기 + SAM 가장자리 정리</h2>{concl}"
            f"<h3>깊이 지표 (테스트 30 장, m_metrics.py 그대로)</h3>{T1}<p class=n>MVSA 원본 = depth_all (494 장 실행, 테스트 장은 test_pad 와 같은 값). 공통 화소 = MoGe·MVSA 원본·새 v1·v2 가 모두 깊이를 가진 화소. 새 v1 = 면 밖에서만 교차확인 실패를 버림, v2 = 면 뒤로 보이는 화소도 버리고 교차확인을 모든 원본 화소에 적용 (v1 메시에서 바닥이 줄어서 고침).</p>"
            f"<h3>무엇이 효과를 냈나 (단계별)</h3>{T2}<p class=n>면에 붙인 화소의 BA 점 오차: 바닥 {sba['kind1_floor']['raw_med']:.2f} % → {sba['kind1_floor']['snap_med']:.2f} % ({sba['kind1_floor']['n']:,} 점, 나빠짐), 벽 {sba['kind1_wall']['raw_med']:.2f} → {sba['kind1_wall']['snap_med']:.2f} % ({sba['kind1_wall']['n']} 점). "
            f"바닥 하나의 평면이 장마다의 MVSA·BA 점보다 약 1 cm 어긋납니다 (추정: 실제 바닥이 완전히 평평하지 않거나 포즈 누적 오차).</p>"
            f"<h3>면 다시 맞추기</h3>{T3}<h3>면 붙이기 · 가장자리 정리 비율</h3>{T4}"
            f"<h3>메시 (같은 TSDF 5 mm · 같은 텍스처 굽기)</h3>{T5}<p class=n>각 칸: 평면 거리 중앙값 · 1 cm 안 비율 (표면을 넓이 고르게 300 만 점 뽑아 측정, 평면 범위 안 10 cm 이내) / 평면에서 5 cm 안 표면이 있는 10 cm 칸 넓이 · FFS/BA 지지칸 덮은 비율. 기준 평면은 c05pl (FFS 로 맞춤) 이라 FFS 쪽에 유리 → 그래서 '자기 면 기준' (각 메시 표면에 따로 맞춘 면까지 거리, p_meshflat.py) 도 같이 적음.</p>"
            f'<p><img src="mvsa/meshview5.jpg" style="width:100%;max-width:1400px"><br><span class=n>같은 키프레임 시점에서 본 메시 음영 (회색 = 면 방향, 검정 = 메시 없음). 3D 비교는 아래 "메시 비교" 칸 4 번째.</span></p>'
            f"<h3>앞뒤 그림 (흰 벽 3 장, 가는 물체 2 장)</h3>{figs}</section>\n{B}\n")
    s = PAGE.read_text(encoding="utf-8")
    bak = SITE / f"mvsa_test.bak_{time.strftime('%Y%m%d_%H%M%S')}.html"; shutil.copy(PAGE, bak)
    if A in s:
        s = re.sub(re.escape(A) + ".*?" + re.escape(B) + "\n?", lambda m: html, s, flags=re.S)
    else:
        s = s.replace("</header>", "</header>\n" + html, 1)
    if "mvsa/mvsa_plane.glb" not in s:
        s = s.replace("const files = ['c05pl/c05pl_tex.glb', 'mvsa/mvsa_chk.glb', 'mvsa/hyb.glb'];", "const files = ['c05pl/c05pl_tex.glb', 'mvsa/mvsa_chk.glb', 'mvsa/hyb.glb', 'mvsa/mvsa_plane.glb'];")
        s = s.replace('<div class="cell"><div class="t">FFS + MVSA 채움 (FFS 빈 곳만 MVSA)</div><div class="m">불러오는 중…</div></div></div>',
                      '<div class="cell"><div class="t">FFS + MVSA 채움 (FFS 빈 곳만 MVSA)</div><div class="m">불러오는 중…</div></div>\n'
                      '<div class="cell"><div class="t">새: MVSA + 면 + SAM 가장자리</div><div class="m">불러오는 중…</div></div></div>')
    PAGE.write_text(s, encoding="utf-8"); print("page", PAGE, "backup", bak, "cells", s.count('class="cell"'))


if __name__ == "__main__":
    main()

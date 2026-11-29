#!/usr/bin/env python3
"""compo: fill verdict.json obj_rows from fit.json + judge/photo_s0.json (no hand-typed numbers)."""
import json
from common import OUT
V = json.loads((OUT / "verdict.json").read_text()); f = json.loads((OUT / "obj/fit.json").read_text())["objects"]
p = json.loads((OUT / "judge/photo_s0.json").read_text())["per_object_kf"]; p1 = json.loads((OUT / "judge/photo_s1.json").read_text())["per_object_kf"]
bf = json.loads((OUT / "obj/fit_bfix.json").read_text())["objects"]
KO = dict(chair_black="의자 (어려움)", cable="케이블 (어려움)", gas_can_a="빨간 기름통", suitcase="여행가방", printer_left="3D 프린터 왼쪽", printer_right="3D 프린터 오른쪽",
          power_strip="멀티탭", spool_desk="필라멘트 빈 릴", carton="종이상자 조각", projector="프로젝터")
rows = []
for n, o in f.items():
    s = o.get("s0", {}); a = s.get("a_gold_to_mesh", {}); b = s.get("b_visible_mesh_to_measured", {}); c = s.get("c_free_space_gold", {})
    x0 = bf.get(n, {}).get("s0", {}); x1 = bf.get(n, {}).get("s1", {})
    st = ("seed0 채택" if x0.get("accept_fixed") else "seed0 거절") + (" / seed1 채택" if x1.get("accept_fixed") else " / seed1 거절") if x0 else "깊이 없음 → 스캔 유지"
    if s and "not measurable" in s.get("why", ""):
        st += " (독립 깊이 부족)"
    sz = s.get("size_consistency", {}).get("max_rel_err")
    rows.append([KO[n], st, o["n_gold"], f"{a.get('median_cm', '-')} / {a.get('p90_cm', '-')}" if a.get("n") else "-",
                 o.get("baseline_gold_to_mesh", {}).get("median_cm", "-"), x0.get("b_fixed", {}).get("median_cm", "-"),
                 f"{x0['mesh_extent_pca_m']} vs {x0['measured_extent_in_mesh_pca_m']}" if x0 else "-",
                 f"{c['share'] * 100:.1f} %" if c.get("n") else "-", f"{p1[n]['diff']:+.2f} dB" if p1[n]["diff"] is not None else "-"])
V["obj_rows"] = rows
(OUT / "verdict.json").write_text(json.dumps(V, indent=1, ensure_ascii=False)); print("\n".join(map(str, rows)))

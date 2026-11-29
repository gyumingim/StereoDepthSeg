#!/usr/bin/env python3
"""compo2: collect the numbers for the verdict/page from the result json files only (no hand-typed numbers).
out: runs/compo2_20261129/verdict_numbers.json"""
import json

from c2common import HARD, NAMES, OUT2, now, wjson

ARMS = [("m1", "M1 v1 측정 껍질 (원래 규칙)"), ("m1v2", "M1 v2 측정 껍질 (다수결 깎기)"), ("m2", "M2 기본 도형"), ("m3_s0", "M3 모양 고정 TRELLIS (seed 0)")]
KO = dict(chair_black="의자 (어려움)", cable="케이블 (어려움)", gas_can_a="빨간 기름통", suitcase="여행가방", printer_left="3D 프린터 왼쪽",
          printer_right="3D 프린터 오른쪽", power_strip="멀티탭", spool_desk="필라멘트 빈 릴", carton="종이상자 조각", projector="프로젝터")


def j(p):
    return json.loads((OUT2 / p).read_text())


def main():
    ph = j("judge/photo2.json"); P = ph["pairs"]; sc = {a: j(f"obj/score_{a}.json") for a, _ in ARMS + [("m3_s1", ""), ("scan", "")]}
    m2 = j("obj/m2.json")["objects"]; asm = j("tex2/assembly.json")
    def g3(key):
        e = P[key]; p = e["partner"]
        return dict(key=key, psnr_common=p["psnr_common"], union=p["psnr_union_black"], hit=p["hit_share_R"], g3=e["g3"],
                    kf_psnr_common=e["kf"]["psnr_common"])
    arms = {}
    for a, label in ARMS:
        s = sc[a]; acc = [n for n in NAMES if n not in HARD and s["objects"][n]["accept"]]
        key = f"{a}_acc_vs_B_tx" if f"{a}_acc_vs_B_tx" in P else "P_tx_vs_B_tx"
        arms[a] = dict(label=label, non_hard_accepted=len(acc), accepted=acc, g2_pass=s["g2_pass"], g3_acc=g3(key), g3_all=g3(f"{a}_all_vs_B_tx"),
                       all_vs_w9=g3(f"{a}_all_vs_B_w9"), all_vs_Ptx=g3(f"{a}_all_vs_P_tx"),
                       arm_pass=bool(s["g2_pass"] and P[key]["g3"]["pass"]))
    s1 = sc["m3_s1"]["objects"]; s0 = sc["m3_s0"]["objects"]
    flips = [n for n in NAMES if s0[n].get("accept") != s1[n].get("accept")]
    objs = []
    for n in NAMES:
        r = dict(name=n, ko=KO[n], hard=n in HARD, n_gold=sc["scan"]["objects"][n].get("n_gold", 0), choice=asm["choice"][n])
        for a in [x for x, _ in ARMS] + ["m3_s1", "scan"]:
            o = sc[a]["objects"][n]
            r[a] = dict(built=o.get("built", False), accept=o.get("accept", False), why=o.get("why"),
                        a=o.get("a_gold_to_mesh", {}), b=o.get("b_fixed", {}), c=o.get("c_free_space_gold", {}).get("share"))
        r["m2_shape"] = m2.get(n, {}).get("chosen"); r["kf_psnr_diff_all_vs_Btx"] = {a: ph["per_object_kf"].get(f"{a}_all_vs_B_tx", {}).get(n, {}).get("diff") for a, _ in ARMS}
        objs.append(r)
    out = dict(made=now(), inputs=["obj/score_*.json", "judge/photo2.json", "obj/m2.json", "tex2/assembly.json"], arms=arms, m3_seed_flips=flips,
               final=dict(choice=asm["choice"], g3=g3("final_vs_B_tx"), vs_w9=g3("final_vs_B_w9"), vs_Ptx=g3("final_vs_P_tx")),
               planes_only=dict(vs_Btx=g3("P_tx_vs_B_tx"), vs_w9=g3("P_tx_vs_B_w9")), Btx_vs_w9=g3("B_tx_vs_B_w9"),
               scan_piece_accepted=[n for n in NAMES if n not in HARD and sc["scan"]["objects"][n]["accept"]], objects=objs,
               n_frames=ph["n_frames"], side_frames=ph["side_frames"])
    wjson(OUT2 / "verdict_numbers.json", out); print(json.dumps({a: (v["non_hard_accepted"], v["g3_acc"]["psnr_common"], v["g3_acc"]["g3"]) for a, v in arms.items()}, indent=0))
    print("final", out["final"]["g3"]["psnr_common"], out["final"]["g3"]["g3"]); print("flips", flips)


if __name__ == "__main__":
    main()

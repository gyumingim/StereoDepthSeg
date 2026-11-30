#!/usr/bin/env python3
"""realism_20261129 c26: what are the NEW 'behind' pixels of a candidate map vs its base? (spec: runs/realism_20261129/c26/GATE.md)
  python r_c26_behind.py OUT.json BASE=path/to/gaussians.pt CAND=path/to/gaussians.pt
Renders only (GPU), exactly r_v2 score: r_v2.Map(path) (R_NO_ISP read from the environment as in r_v2), the 200 OPEN side poses
(ruler_v2/side_poses.npz T[open], K), FFS-mesh depth ruler_v2/mesh_depth.npz Z[open] (float16 -> float32), valid area appear/common.vmask.
Per-pixel terms copied from r_v2.g3g4 (r_v2.py:267-271):
  hit = (D > 0) & vm ; tol = max(0.05, 0.05 * D)
  hole    = (al < 0.5) & hit
  floater = (al >= 0.5) & hit & (ed < D - tol)
  behind  = (al >= 0.5) & hit & (ed > D + tol)          per-pose term = count / max(hit.sum(), 1), map term = mean over poses
  on-mesh = (al >= 0.5) & hit & (|ed - D| <= tol)        (the complement of floater/behind among alpha >= 0.5 hit pixels)
N = behind_cand & ~behind_base, classified by the BASE render: F floater_base ('fog removed'), S on-mesh base ('new see-through'),
H hole_base, O anything else (only non-finite depth can land here, since N is inside hit). Reverse set = behind_base & ~behind_cand
(classified the same way by the CAND render). Side number: S5 = N pixels with |ed_base - D| <= 0.05 m absolute (GATE's literal 5 cm).
Mesh support (< 2 FFS keyframes) is not exposed by r_v2 -> "not measured".
Writes OUT.json and OUT_sheet.jpg (6 poses with largest N: base RGB | cand RGB | class map F green, S red, H blue, O white on grey base).
"""
import heapq, json, os, sys, time
from pathlib import Path

import cv2
import numpy as np

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))
import r_v2  # noqa: E402
from r_v2 import RV, Map, check_frozen, cams, vmask  # noqa: E402

CLS = ("F", "S", "H", "O")
COL = {"F": (0, 255, 0), "S": (255, 0, 0), "H": (0, 0, 255), "O": (255, 255, 255)}   # RGB


def terms(ed, al, D, hit, tol):
    ok = al >= 0.5
    return dict(hole=(~ok) & hit, floater=ok & hit & (ed < D - tol), behind=ok & hit & (ed > D + tol),
                onmesh=ok & hit & (np.abs(ed - D) <= tol))


def classify(sel, t):
    F = sel & t["floater"]; S = sel & t["onmesh"]; H = sel & t["hole"]; O = sel & ~(F | S | H)
    return dict(F=F, S=S, H=H, O=O)


def shares(c, n):
    return {k: (float(c[k]) / n if n else None) for k in CLS}


def main():
    import torch
    out = Path(sys.argv[1]); args = dict(a.split("=", 1) for a in sys.argv[2:]); pb, pc = args["BASE"], args["CAND"]
    t0 = time.time(); frozen = check_frozen()
    sp = np.load(RV / "side_poses.npz"); Dm = np.load(RV / "mesh_depth.npz")["Z"]; K = sp["K"]; sel = sp["open"]
    kf, _, _, (W, H), c0 = cams(); vm = vmask(c0, W, H)
    mb, mc = Map(pb), Map(pc)
    P = sp["T"][sel]; Ds = Dm[sel]
    tot = {k: 0 for k in CLS}; tot_rev = {k: 0 for k in CLS}; s5 = 0; exc = {k: [0.0, 0] for k in CLS}
    beh_b, beh_c, rows, top = [], [], [], []
    for i, Tn in enumerate(P):
        Ti = np.linalg.inv(Tn)
        rb, eb, ab = mb.render(Ti, K); rc, ec, ac = mc.render(Ti, K)
        eb = eb.cpu().numpy(); ab = ab.cpu().numpy(); ec = ec.cpu().numpy(); ac = ac.cpu().numpy()
        D = Ds[i].astype(np.float32); hit = (D > 0) & vm; nh = max(int(hit.sum()), 1); tol = np.maximum(0.05, 0.05 * D)
        tb = terms(eb, ab, D, hit, tol); tc = terms(ec, ac, D, hit, tol)
        beh_b.append(float(tb["behind"].sum() / nh)); beh_c.append(float(tc["behind"].sum() / nh))
        N = tc["behind"] & ~tb["behind"]; Rv = tb["behind"] & ~tc["behind"]
        cl = classify(N, tb); clr = classify(Rv, tc)
        cnt = {k: int(cl[k].sum()) for k in CLS}; cntr = {k: int(clr[k].sum()) for k in CLS}
        for k in CLS:
            tot[k] += cnt[k]; tot_rev[k] += cntr[k]
            if cnt[k]:
                exc[k][0] += float((ec[cl[k]] - D[cl[k]]).sum()); exc[k][1] += cnt[k]
        s5 += int((N & (ab >= 0.5) & (np.abs(eb - D) <= 0.05)).sum())
        n = int(N.sum())
        rows.append(dict(i=i, side_pose=int(sel[i]), n_hit=nh, n_new=n, counts=cnt, n_rev=int(Rv.sum()), counts_rev=cntr,
                         behind_base=beh_b[-1], behind_cand=beh_c[-1]))
        if len(top) < 6 or n > top[0][0]:
            cm = np.zeros((H, W), np.uint8)
            for j, k in enumerate(CLS):
                cm[cl[k]] = j + 1
            item = (n, i, (rb.cpu().numpy() * vm[..., None] * 255).astype(np.uint8), (rc.cpu().numpy() * vm[..., None] * 255).astype(np.uint8), cm)
            if len(top) < 6:
                heapq.heappush(top, item)
            else:
                heapq.heapreplace(top, item)
    info_b, info_c = mb.info, mc.info
    del mb, mc; torch.cuda.empty_cache()
    nN = sum(tot.values()); nR = sum(tot_rev.values())
    top10 = sorted(rows, key=lambda r: -r["n_new"])[:10]
    res = dict(made=r_v2.now(), script=__file__, spec="runs/realism_20261129/c26/GATE.md",
               inputs=dict(BASE=pb, CAND=pc, side_poses=str(RV / "side_poses.npz"), mesh_depth=str(RV / "mesh_depth.npz"), n_poses=len(P),
                           R_NO_ISP=os.environ.get("R_NO_ISP"), ruler_sha=frozen, info_base=info_b, info_cand=info_c),
               definitions=dict(hit="(D>0)&vm", tol="max(0.05, 0.05*D)", hole="al<0.5", floater="al>=0.5 & ed<D-tol", behind="al>=0.5 & ed>D+tol",
                                onmesh="al>=0.5 & |ed-D|<=tol", N="behind_cand & ~behind_base, classes by BASE render",
                                rev="behind_base & ~behind_cand, classes by CAND render", source="r_v2.py g3g4 lines 267-271"),
               behind_base=float(np.mean(beh_b)), behind_cand=float(np.mean(beh_c)),
               n_new=nN, totals=tot, shares=shares(tot, nN), S_share_lt_1_3=(tot["S"] / nN < 1 / 3) if nN else None,
               S5_abs_5cm_share=(s5 / nN if nN else None),
               n_rev=nR, totals_rev=tot_rev, shares_rev=shares(tot_rev, nR), net_new_minus_rev=nN - nR,
               mean_excess_m={k: (exc[k][0] / exc[k][1] if exc[k][1] else None) for k in CLS},
               mesh_support_lt2_share="not measured (r_v2 exposes no per-mesh-pixel FFS support count)",
               top10=[dict(i=r["i"], side_pose=r["side_pose"], n_new=r["n_new"], shares=shares(r["counts"], r["n_new"]),
                           behind_base=r["behind_base"], behind_cand=r["behind_cand"], n_rev=r["n_rev"]) for r in top10],
               per_pose=rows)
    # contact sheet (half size tiles)
    tiles = []
    for n, i, ib, ic, cm in sorted(top, key=lambda x: -x[0]):
        g = cv2.cvtColor(cv2.cvtColor(ib, cv2.COLOR_RGB2GRAY), cv2.COLOR_GRAY2RGB) // 3
        for j, k in enumerate(CLS):
            g[cm == j + 1] = COL[k]
        row = [cv2.resize(x, (W // 2, H // 2), interpolation=cv2.INTER_AREA) for x in (ib, ic, g)]
        lab = [f"base  pose {i} (side {int(sel[i])})", "cand", "N=%d F%.2f S%.2f H%.2f" % (n, *[(cm == j + 1).sum() / max(n, 1) for j in range(3)])]
        for x, t in zip(row, lab):
            cv2.putText(x, t, (8, 22), cv2.FONT_HERSHEY_SIMPLEX, 0.6, (255, 255, 0), 2)
        tiles.append(np.concatenate(row, 1))
    sheet = out.with_name(out.stem + "_sheet.jpg")
    if tiles:
        cv2.imwrite(str(sheet), cv2.cvtColor(np.concatenate(tiles, 0), cv2.COLOR_RGB2BGR), [cv2.IMWRITE_JPEG_QUALITY, 85])
    res["sheet"] = str(sheet); res["runtime_s"] = round(time.time() - t0, 1)
    out.parent.mkdir(parents=True, exist_ok=True); out.write_text(json.dumps(res, indent=1))
    print(json.dumps({k: res[k] for k in ("behind_base", "behind_cand", "n_new", "shares", "S_share_lt_1_3", "S5_abs_5cm_share", "n_rev",
                                          "shares_rev", "mean_excess_m", "runtime_s")}), flush=True)


if __name__ == "__main__":
    main()

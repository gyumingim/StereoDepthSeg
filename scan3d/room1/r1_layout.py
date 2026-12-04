#!/usr/bin/env python3
"""room1 phase A2 (2026-12-04): room layout closure. CPU. Input = r1_shell surfaces (v0), output = a closed Manhattan shell.
  (1) every wall/door surface -> 2D line on the main floor plane (normal projected onto the floor). Dominant direction = area-weighted
      mean of 4*angle; walls within 10 deg of an axis are snapped, others listed as off-axis (not used). Parallel lines whose offsets are
      within 8 cm are merged (single linkage, area-weighted offset). A merged line is usable if its surfaces were seen in >= 3 keyframes
      (sum of n_kf) and span >= 0.5 m.
  (2) footprint: the usable lines + a 0.5 m grid (grid cuts closer than 0.25 m to a wall line dropped) cut the floor into rectangles;
      floor evidence = 10 cm cells holding own-plane floor-segment points (within 5 cm of the floor plane) from >= 3 keyframes, plus
      0.4 m discs around the camera path, morphologically closed by 0.5 m. A rectangle is inside if evidence covers >= 35 % of it; only the 4-connected inside
      component holding most camera positions is kept. Each usable wall then: rectangles between it and the
      nearest inside rectangle on its room side (<= 2.5 m, within its span) are filled (floor hidden by furniture), and weak (< 50 %
      evidence) inside rectangles beyond it within its span are removed (floor seen through doors). Sides with no wall = staircase of
      the 0.5 m grid ('closure' walls). Footprint boundary edges = walls (walls meet by construction). Lines with
      inside on both sides are 'interior' (furniture-like / partial pieces) -> listed, not used.
  (3) walls extruded from the floor plane to the main ceiling plane (extrapolated); floor = footprint; ceiling = footprint lifted onto
      the ceiling plane. Doors are not cut out: they are textured on their wall from the photos.
  HINT=layout_hint_user.json OUTSFX=closed_v2: apply the recorded user correction (r1_make_hint.py) -> surfaces_closed_v2.*;
      boundary wall pieces less than half covered by v1 walls get source 'user hint' (forced never-seen in r1_texture), v1 walls no longer on the boundary are listed (user_hint.removed_v1_walls).
Out: OUT/surfaces_closed.npz (same keys as surfaces.npz), OUT/surfaces_closed.json (layout log + table), OUT/layout_lines.json.
  py.sh r1_layout.py
"""
import json, os, time
import cv2
import numpy as np
from r1_common import *  # noqa
from r1_shell import triangulate

CELL = 0.02; SNAP_DEG = 10; MERGE = 0.08; EV = 0.10; COVER = 0.35; GRID = 0.5; EXT = 2.5


def main():
    t0 = time.time(); Sf = np.load(OUT / "surfaces.npz"); info = json.loads((OUT / "surfaces.json").read_text()); D = dict(np.load(OUT / "segs.npz"))
    kf, T, K, W, H, vm = cams(); cam = T[:, :3, 3]
    Fi, Ci = info["main_floor"], info["main_ceiling"]; nf = Sf[f"s{Fi}_n"][:3]; of = float(Sf[f"s{Fi}_n"][3])
    if np.median(cam @ nf + of) < 0:
        nf, of = -nf, -of
    nc, oc = (Sf[f"s{Ci}_n"][:3], float(Sf[f"s{Ci}_n"][3])) if Ci is not None else (None, None)
    if nc is not None and np.median(cam @ nc + oc) < 0:
        nc, oc = -nc, -oc
    ex = np.array([1.0, 0, 0]); b1 = ex - (ex @ nf) * nf; b1 /= np.linalg.norm(b1); b2 = np.cross(nf, b1)
    p0 = -of * nf
    walls = []
    for r in info["surfaces"]:
        if r["type"] not in ("wall", "door"):
            continue
        k = r["id"]; n = Sf[f"s{k}_n"][:3]; m = n - (n @ nf) * nf; m /= np.linalg.norm(m)
        th = np.arctan2(m @ b2, m @ b1); Vc = Sf[f"s{k}_V"]
        walls.append(dict(id=k, type=r["type"], th=th, m=m, area=r["area_m2"], raw=r["raw_support_m2"], n_kf=r["n_kf"], V=Vc, src=r["source"]))
    w = np.array([x["raw"] for x in walls]); z = np.sum(w * np.exp(4j * np.array([x["th"] for x in walls])))
    th0 = np.angle(z) / 4
    for _ in range(3):   # robust: re-estimate from walls within 3 deg of the current direction
        dv = np.array([(x["th"] - th0 + np.pi / 4) % (np.pi / 2) - np.pi / 4 for x in walls]); kk = np.abs(dv) < np.radians(3)
        if kk.sum() >= 2:
            th0 = th0 + float(np.sum(w[kk] * dv[kk]) / w[kk].sum())
    a1 = np.cos(th0) * b1 + np.sin(th0) * b2; a2 = np.cross(nf, a1)
    xy = lambda P: np.stack([(P - p0) @ a1, (P - p0) @ a2], -1)
    lines = {0: [], 1: []}; off_axis = []
    for x in walls:
        d = np.degrees((x["th"] - th0 + np.pi / 4) % (np.pi / 2) - np.pi / 4)
        if abs(d) > SNAP_DEG:
            off_axis.append(dict(id=x["id"], dev_deg=round(float(d), 1), area=x["area"])); continue
        ax = 0 if abs(x["m"] @ a1) > abs(x["m"] @ a2) else 1    # ax 0: normal ~ a1 -> line x = c
        Q = xy(x["V"]); c = float(np.median(Q[:, ax])); sp = Q[:, 1 - ax]
        lines[ax].append(dict(id=x["id"], type=x["type"], c=c, lo=float(sp.min()), hi=float(sp.max()), area=x["area"], raw=x["raw"], n_kf=x["n_kf"],
                              snap_dev_deg=round(float(d), 2), src=x["src"]))
    merged = {0: [], 1: []}
    for ax in (0, 1):
        L = sorted(lines[ax], key=lambda q: q["c"]); cur = []
        for q in L + [None]:
            if q is not None and (not cur or q["c"] - cur[-1]["c"] <= MERGE):
                cur.append(q); continue
            if cur:
                wa = np.array([max(t["raw"], 1e-3) for t in cur])
                merged[ax].append(dict(axis=ax, c=float(np.sum(wa * [t["c"] for t in cur]) / wa.sum()), members=[t["id"] for t in cur],
                                       lo=min(t["lo"] for t in cur), hi=max(t["hi"] for t in cur), n_kf=int(sum(t["n_kf"] for t in cur)),
                                       spread_cm=round((cur[-1]["c"] - cur[0]["c"]) * 100, 1), raw=round(float(wa.sum()), 2)))
            cur = [q] if q is not None else []
    for ax in (0, 1):
        for g in merged[ax]:
            g["usable"] = bool(g["n_kf"] >= 3 and g["hi"] - g["lo"] >= 0.5)
    # floor evidence
    own = D["own"]; cls = D["cls"]; ps = D["pseg"]; P = D["P"].astype(np.float64)
    sel = own[ps] & (cls[ps] == 1) & (np.abs(P @ nf + of) < 0.05)
    E = xy(P[sel]); ekf = D["kf"][ps[sel]]; C2 = xy(cam - np.outer(cam @ nf + of, nf))
    allxy = np.concatenate([E, C2]); lo = allxy.min(0) - 1.0; hi = allxy.max(0) + 1.0
    for ax in (0, 1):
        for g in merged[ax]:
            if g["usable"]:
                lo[ax] = min(lo[ax], g["c"] - 0.5); hi[ax] = max(hi[ax], g["c"] + 0.5)
    nx, ny = (np.ceil((hi - lo) / EV)).astype(int) + 1
    ix = ((E - lo) / EV).astype(int); key = np.unique(np.stack([ix[:, 0], ix[:, 1], ekf], 1), axis=0)
    cnt = np.zeros((ny, nx), np.int32); np.add.at(cnt, (key[:, 1], key[:, 0]), 1)
    ev = (cnt >= 3).astype(np.uint8)
    for c in C2:
        cv2.circle(ev, (int((c[0] - lo[0]) / EV), int((c[1] - lo[1]) / EV)), int(0.4 / EV), 1, -1)
    ev = cv2.morphologyEx(ev, cv2.MORPH_CLOSE, cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (11, 11))).astype(bool)   # close 0.5 m gaps (furniture legs, sparse FFS)
    evx = np.nonzero(ev.any(0))[0]; evy = np.nonzero(ev.any(1))[0]
    ev_lo = lo + np.array([evx.min(), evy.min()]) * EV; ev_hi = lo + np.array([evx.max() + 1, evy.max() + 1]) * EV
    cuts = {}; closure = []; wallc = {}
    for ax in (0, 1):
        wc = sorted(g["c"] for g in merged[ax] if g["usable"]); wallc[ax] = wc
        grid = np.arange(np.floor(ev_lo[ax] / GRID) * GRID, ev_hi[ax] + GRID, GRID)
        grid = [float(v) for v in grid if all(abs(v - c) > GRID / 2 for c in wc)]
        cuts[ax] = np.array(sorted(wc + grid))
    X, Y = cuts[0], cuts[1]; inside = np.zeros((len(Y) - 1, len(X) - 1), bool); cov = np.zeros_like(inside, float)
    for i in range(len(X) - 1):
        for j in range(len(Y) - 1):
            x0, x1 = [int(round((v - lo[0]) / EV)) for v in (X[i], X[i + 1])]; y0, y1 = [int(round((v - lo[1]) / EV)) for v in (Y[j], Y[j + 1])]
            blk = ev[max(0, y0):max(y0 + 1, y1), max(0, x0):max(x0 + 1, x1)]
            cov[j, i] = blk.mean() if blk.size else 0; inside[j, i] = cov[j, i] >= COVER
    inside0 = inside.copy()
    # extend the floor to each seen wall (floor hidden by furniture along walls), and cut weak floor seen beyond it (through doors)
    xc = (X[:-1] + X[1:]) / 2; yc = (Y[:-1] + Y[1:]) / 2; ext_log = []
    for ax in (0, 1):
        cc_, oc_ = (xc, yc) if ax == 0 else (yc, xc)
        for g in merged[ax]:
            if not g["usable"]:
                continue
            k = int(np.argmin(np.abs(cuts[ax] - g["c"])))   # cells < k on the low side, >= k on the high side
            nfill = ncut = 0
            for j in np.nonzero((oc_ >= g["lo"] - GRID / 2) & (oc_ <= g["hi"] + GRID / 2))[0]:
                strip = inside[:, j] if ax == 1 else inside[j, :]
                c0 = cov[:, j] if ax == 1 else cov[j, :]
                low = [q for q in range(k - 1, -1, -1) if g["c"] - cc_[q] <= EXT]; high = [q for q in range(k, len(cc_)) if cc_[q] - g["c"] <= EXT]
                sl, sh = c0[low].sum() if low else 0, c0[high].sum() if high else 0
                room, far = (low, high) if sl >= sh else (high, low)
                hit_ = [q for q in room if strip[q]]
                if hit_:
                    q0 = hit_[0]
                    for q in room:
                        if q == q0:
                            break
                        if not strip[q]:
                            strip[q] = True; nfill += 1
                outer = any(abs(c2 - g["c"]) <= 1.0 and (c2 - g["c"]) * (1 if far is high else -1) > 0 for c2 in wallc[ax])
                for q in ([] if outer else far):   # an inner parallel piece does not cut in front of an outer wall
                    if strip[q] and c0[q] < 0.5:
                        strip[q] = False; ncut += 1
            ext_log.append(dict(axis=ax, c=round(g["c"], 3), fill_cells=nfill, cut_cells=ncut))
    nl, lab = cv2.connectedComponents(inside.astype(np.uint8), connectivity=4)
    if nl > 2:
        ci = np.searchsorted(X, C2[:, 0]) - 1; cj = np.searchsorted(Y, C2[:, 1]) - 1
        ok = (ci >= 0) & (ci < inside.shape[1]) & (cj >= 0) & (cj < inside.shape[0])
        votes = np.bincount(lab[cj[ok], ci[ok]], minlength=nl); votes[0] = 0; inside = lab == np.argmax(votes)
    hint_log = None
    if os.environ.get("HINT"):   # recorded manual layout correction (r1_make_hint.py): union with a rectangle, fill enclosed holes
        hint = json.loads(open(os.environ["HINT"]).read()); rx, ry = hint["rect_room_axes"]["x"], hint["rect_room_axes"]["y"]
        xc_ = (X[:-1] + X[1:]) / 2; yc_ = (Y[:-1] + Y[1:]) / 2; before = inside.copy()
        inside = inside | ((yc_[:, None] > ry[0]) & (yc_[:, None] < ry[1]) & (xc_[None, :] > rx[0]) & (xc_[None, :] < rx[1]))
        out_ = np.pad(~inside, 1, constant_values=True).astype(np.uint8); nl_, lab_ = cv2.connectedComponents(out_, connectivity=4)
        holes = (lab_[1:-1, 1:-1] != lab_[0, 0]) & ~inside; inside = inside | holes
        hint_log = dict(file=os.environ["HINT"], cells_added_rect=int((inside & ~before).sum() - holes.sum()), cells_hole_filled=int(holes.sum()))
    # boundary edges
    edges = []   # (axis, c, s0, s1, inward sign)
    pad = np.pad(inside, 1)
    for i in range(len(X)):
        for j in range(len(Y) - 1):
            a, b = pad[j + 1, i], pad[j + 1, i + 1]
            if a != b:
                edges.append((0, X[i], Y[j], Y[j + 1], 1 if b else -1))
    for j in range(len(Y)):
        for i in range(len(X) - 1):
            a, b = pad[j, i + 1], pad[j + 1, i + 1]
            if a != b:
                edges.append((1, Y[j], X[i], X[i + 1], 1 if b else -1))
    edges.sort(key=lambda e: (e[0], e[1], e[4], e[2])); wl = []
    for e in edges:
        if wl and wl[-1][0] == e[0] and abs(wl[-1][1] - e[1]) < 1e-9 and wl[-1][4] == e[4] and abs(wl[-1][3] - e[2]) < 1e-9:
            wl[-1] = (e[0], e[1], wl[-1][2], e[3], e[4])
        else:
            wl.append(e)
    old_edges = None
    if hint_log is not None:   # walls of the run without the hint (v1), to tell new (user hint) walls and list removed ones
        v1 = json.loads((OUT / "surfaces_closed.json").read_text())
        old_edges = [(r["axis"], r["offset"], r["s0"], r["s1"], r["sign"]) for r in v1["surfaces"] if r["type"] == "wall"]
        hint_log["removed_v1_walls"] = [r["id"] for r in v1["surfaces"] if r["type"] == "wall" and not any(
            w_[0] == r["axis"] and abs(w_[1] - r["offset"]) < 1e-3 and w_[4] == r["sign"] and w_[2] <= r["s0"] + 1e-3 and w_[3] >= r["s1"] - 1e-3 for w_ in wl)]
    used = set(); interior = []
    for ax in (0, 1):
        for g in merged[ax]:
            g["boundary"] = any(w_[0] == ax and abs(w_[1] - g["c"]) < 1e-6 for w_ in wl)
            if g["usable"] and not g["boundary"]:
                interior.append(dict(axis=ax, c=round(g["c"], 3), members=g["members"], span_m=round(g["hi"] - g["lo"], 2)))
    # surfaces
    save = {}; rows = []; sid = 0
    upv = nf

    def add(typ, n, o, t1, t2, maskfun, urng, vrng, extra):
        nonlocal sid
        pw = -o * n; u0, v0 = urng[0], vrng[0]; nu = int(np.ceil((urng[1] - urng[0]) / CELL)); nv = int(np.ceil((vrng[1] - vrng[0]) / CELL))
        U = u0 + (np.arange(nu) + 0.5) * CELL; V = v0 + (np.arange(nv) + 0.5) * CELL; UU, VV = np.meshgrid(U, V)
        Pc = pw + UU[..., None] * t1 + VV[..., None] * t2; m = maskfun(Pc)
        if m.sum() < 4:
            return
        V2, Fc = triangulate(m, None, None)
        Xv = pw + (u0 + V2[:, 0] * CELL)[:, None] * t1 + (v0 + V2[:, 1] * CELL)[:, None] * t2
        save.update({f"s{sid}_mask": m, f"s{sid}_frame": np.array([t1, t2, pw]), f"s{sid}_uv0": np.array([u0, v0]), f"s{sid}_V": Xv, f"s{sid}_V2": V2,
                     f"s{sid}_F": Fc, f"s{sid}_n": np.r_[n, o]})
        rows.append(dict(id=sid, type=typ, area_m2=round(float(m.sum() * CELL * CELL), 2), tris=int(len(Fc)), **extra)); sid += 1
    fp_lo = np.array([X[0], Y[0]]); res = 0.02; fx = int(np.ceil((X[-1] - X[0]) / res)); fy = int(np.ceil((Y[-1] - Y[0]) / res))
    FP = np.zeros((fy, fx), bool)
    for i in range(len(X) - 1):
        for j in range(len(Y) - 1):
            if inside[j, i]:
                FP[int(round((Y[j] - Y[0]) / res)):int(round((Y[j + 1] - Y[0]) / res)), int(round((X[i] - X[0]) / res)):int(round((X[i + 1] - X[0]) / res))] = True

    def in_fp(Pc):
        Pf = Pc - ((Pc @ nf + of)[..., None]) * nf; Q = np.stack([(Pf - p0) @ a1, (Pf - p0) @ a2], -1)
        ii = ((Q[..., 0] - fp_lo[0]) / res).astype(int); jj = ((Q[..., 1] - fp_lo[1]) / res).astype(int)
        ok = (ii >= 0) & (jj >= 0) & (ii < fx) & (jj < fy); r = np.zeros(ii.shape, bool); r[ok] = FP[jj[ok], ii[ok]]; return r
    add("floor", nf, of, a1, a2, in_fp, (X[0], X[-1]), (Y[0], Y[-1]), dict(source="footprint"))
    if nc is not None:
        t1c = a1 - (a1 @ nc) * nc; t1c /= np.linalg.norm(t1c); t2c = np.cross(nc, t1c)
        corners = [p0 + x * a1 + y * a2 for x in (X[0], X[-1]) for y in (Y[0], Y[-1])]
        cc = [((q - (q @ nc + oc) / (nf @ nc) * nf) - (-oc * nc)) for q in corners]
        uu = [c_ @ t1c for c_ in cc]; vv = [c_ @ t2c for c_ in cc]
        add("ceiling", nc, oc, t1c, t2c, in_fp, (min(uu), max(uu)), (min(vv), max(vv)), dict(source="footprint lifted to ceiling plane"))
    hmax = 2.6 if nc is None else None
    for (ax, c, s0, s1, sg) in wl:
        an, al = (a1, a2) if ax == 0 else (a2, a1)
        n = sg * an; base = p0 + (c * an) + 0 * al; o = -float(n @ base)
        t1 = np.cross(upv, n); t1 /= np.linalg.norm(t1); t2 = np.cross(n, t1); pw = -o * n
        e0 = p0 + c * an + s0 * al; e1 = p0 + c * an + s1 * al
        ua, ub = sorted([float((e0 - pw) @ t1), float((e1 - pw) @ t1)]); vfl = float((e0 - pw) @ t2) - float(e0 @ nf + of) / float(t2 @ nf)

        def wm(Pc):
            h = Pc @ nf + of; ok = h >= 0
            ok &= (Pc @ nc + oc >= 0) if nc is not None else (h <= hmax)
            return ok
        top = 3.5
        g = next((g for g in merged[ax] if abs(g["c"] - c) < 1e-6), None)
        mem = g["members"] if g else []
        typ = "wall"
        src = "merged line" if g else "closure (floor extent, no wall seen)"
        if hint_log is not None and old_edges is not None and sum(max(0.0, min(oe[3], s1) - max(oe[2], s0)) for oe in old_edges if oe[0] == ax and abs(oe[1] - c) < 1e-3 and oe[4] == sg) < 0.5 * (s1 - s0):
            src = "user hint"
        add(typ, n, o, t1, t2, wm, (ua, ub), (vfl, vfl + top), dict(source=src, members=mem,
                                                                  length_m=round(s1 - s0, 2), axis=ax, offset=round(float(c), 3), s0=round(float(s0), 4), s1=round(float(s1), 4), sign=int(sg),
                                                                  has_door=any(m_ in [q["id"] for q in lines[ax] if q["type"] == "door"] for m_ in mem)))
    SFX = os.environ.get("OUTSFX", "closed")
    np.savez_compressed(OUT / f"surfaces_{SFX}.npz", up=nf, cell=CELL, n=sid, **save)
    fp_area = float(FP.sum() * res * res); bb = (X[-1] - X[0], Y[-1] - Y[0])
    ins = np.nonzero(FP); fpx = (ins[1].max() - ins[1].min() + 1) * res; fpy = (ins[0].max() - ins[0].min() + 1) * res
    nw0 = sum(1 for r in info["surfaces"] if r["type"] in ("wall", "door"))
    lay = dict(made=time.strftime("%F %T"), script=__file__, inputs=[str(OUT / "surfaces.npz"), str(OUT / "segs.npz")],
               params=dict(snap_deg=SNAP_DEG, merge_m=MERGE, evidence_cell_m=EV, evidence_min_kf=3, cam_disc_m=0.4, cover=COVER),
               dominant_dir_deg=round(float(np.degrees(th0)), 2), walls_before=nw0, off_axis=off_axis,
               merged_lines=[{k: v for k, v in g.items()} for ax in (0, 1) for g in merged[ax]],
               n_merged_lines=len(merged[0]) + len(merged[1]), n_usable_lines=sum(g["usable"] for ax in (0, 1) for g in merged[ax]),
               interior_lines=interior, extension_log=ext_log, user_hint=hint_log, cells_inside_before_extension=int(inside0.sum()), walls_after=len(wl),
               walls_after_from_seen_lines=sum(1 for r in rows if r["type"] == "wall" and r["source"] == "merged line"),
               walls_after_user_hint=sum(1 for r in rows if r["type"] == "wall" and r["source"] == "user hint"),
               footprint_area_m2=round(fp_area, 2), footprint_extent_m=[round(float(fpx), 2), round(float(fpy), 2)], cells_inside=int(inside.sum()),
               cell_grid=[len(X) - 1, len(Y) - 1], ceiling_height_m=round(float((-oc * nc) @ nf + of), 3) if nc is not None else None,
               frame=dict(p0=p0.tolist(), a1=a1.tolist(), a2=a2.tolist(), nf=nf.tolist()), cuts_x=X.tolist(), cuts_y=Y.tolist(), inside=inside.astype(int).tolist(),
               surfaces=rows, totals=dict(by_type={t: sum(1 for r in rows if r["type"] == t) for t in ("floor", "wall", "door", "ceiling")},
                                          area_m2=round(sum(r["area_m2"] for r in rows), 2)), runtime_s=round(time.time() - t0, 1))
    jdump(lay, OUT / f"surfaces_{SFX}.json")
    print("DONE", {k: v for k, v in lay.items() if k not in ("merged_lines", "surfaces", "inside", "cuts_x", "cuts_y", "frame")}, flush=True)


if __name__ == "__main__":
    main()

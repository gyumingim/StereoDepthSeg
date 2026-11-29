#!/usr/bin/env python3
"""compo2 texturing + assembly (CPU). ONE texturer for everything = compo/c6_texture.texture_mesh (imported unchanged; only its
module-global OUT is pointed at runs/compo2_20261129 so its jpg side-output lands here). Real desk-keyframe photos only.
GLBs (runs/compo2_20261129):
  tex_121801_compo2_Btx.glb   baseline R geometry (welded) re-textured, visibility scene = baseline
  tex_121801_compo2_Ptx.glb   planes (re-textured, scene = remainder + planes) + B_tx remainder (faces not replaced by planes)
  tex_121801_compo2_<arm>_<acc|all>.glb   P_tx minus scan pieces of the chosen objects + those objects (re-textured; planes re-textured
                              with the objects in the visibility scene); acc = accepted objects of score_<arm>.json, all = every built object
  tex_121801_compo2.glb       final: per object the accepted arm (seed-0 / deterministic) with the lowest (a) gold median, else scan piece
Remainder texels = B_tx texels (computed with baseline-geometry visibility) — stated mix.
out: + tex2/*.json"""
import json

import numpy as np
import open3d as o3d

from c2common import HARD, NAMES, OUT1, OUT2, desk_kf, load_mesh, now, wjson
import c6_texture as T6  # noqa: E402
import glb  # noqa: E402  (compo/glb.py)

T6.OUT = OUT2
ARMS = ["m1", "m1v2", "m2", "m3_s0"]


def scene(Vs, Fs):
    V = np.concatenate(Vs); F = []; off = 0
    for v, f in zip(Vs, Fs):
        F.append(f + off); off += len(v)
    sc = o3d.t.geometry.RaycastingScene(nthreads=8)
    sc.add_triangles(o3d.core.Tensor(V.astype(np.float32)), o3d.core.Tensor(np.concatenate(F).astype(np.uint32))); return sc


def compact(V, F):
    u, inv = np.unique(F.ravel(), return_inverse=True); return V[u], inv.reshape(F.shape)


def main():
    (OUT2 / "tex").mkdir(exist_ok=True); (OUT2 / "tex2").mkdir(exist_ok=True)
    kfs, TT, K, W, H, sel = desk_kf(); views = [(k, TT[k]) for k in kfs]
    b = np.load(OUT1 / "baseline_R.npz"); BV0, BF0 = b["V"].astype(np.float64), b["F"].astype(np.int64)
    # weld by position (the GLB splits vertices at UV seams) so xatlas sees connected charts; face order kept
    q = np.round(BV0[np.unique(BF0)] / 1e-6).astype(np.int64); used = np.unique(BF0)
    _, first, inv = np.unique(q, axis=0, return_index=True, return_inverse=True); remap = -np.ones(len(BV0), np.int64); remap[used] = inv.ravel()
    BV = BV0[used][first]; BF = remap[BF0]
    pl = np.load(OUT1 / "planes/planes.npz"); PV, PF = pl["V"], pl["F"]; rep = np.zeros(len(BF), bool); rep[pl["replaced_rows"]] = True
    pj = json.loads((OUT1 / "planes/planes.json").read_text())["planes"]
    info = {}
    # B_tx
    sc = scene([BV], [BF]); Bm, i = T6.texture_mesh(BV, BF, sc, views, K, W, H, "B_tx"); info["B_tx"] = i; print("B_tx", i, flush=True)
    Bm["extras"] = dict(kind="baseline w9 geometry in R, re-textured with the compo texturer")
    glb.write(OUT2 / "tex_121801_compo2_Btx.glb", [dict(Bm, name="baseline_R_tx")])

    def remainder(remove):
        F = Bm["F"][~remove]; u = np.unique(F); r = -np.ones(len(Bm["V"]), np.int64); r[u] = np.arange(len(u))
        return dict(name="scan_remainder", V=Bm["V"][u], F=r[F], UV=Bm["UV"][u], img_bytes=Bm["img_bytes"], mime=Bm["mime"],
                    extras=dict(kind="baseline faces in R (incl. rejected objects' scan pieces), B_tx texture")), BV, BF[~remove]

    def build(objs, tag):
        remove = rep.copy()
        for nm in objs:
            remove[np.load(OUT1 / "obj" / nm / "scan_piece.npz")["face_rows"]] = True
        rem, RV, RF = remainder(remove)
        sc = scene([RV, PV] + [v for v, f in objs.values()], [RF, PF] + [f for v, f in objs.values()]); meshes = []; inf = {}
        for nm, (v, f) in objs.items():
            m, i = T6.texture_mesh(v, f, sc, views, K, W, H, f"{tag}_obj_{nm}"); m["extras"] = dict(kind=f"{tag} object mesh, texture from real photos")
            m["name"] = f"obj_{nm}"; meshes.append(m); inf[nm] = i
        for pn, p in pj.items():
            if not p.get("found"):
                continue
            n_, d_ = np.array(p["n"]), p["d"]; fs = np.abs(PV[PF].mean(1) @ n_ + d_) < 1e-4; v2, f2 = compact(PV, PF[fs])
            m, i = T6.texture_mesh(v2, f2, sc, views, K, W, H, f"{tag}_plane_{pn}"); m["name"] = f"plane_{pn}"
            m["extras"] = dict(kind="RANSAC plane from measured depth (compo_20261129), texture from real photos"); meshes.append(m); inf[f"plane_{pn}"] = i
        meshes.append(rem); out = OUT2 / f"tex_121801_compo2_{tag}.glb"; glb.write(out, meshes)
        wjson(OUT2 / "tex2" / f"{tag}.json", dict(made=now(), tag=tag, objects=list(objs), meshes=inf, remainder_faces=int(len(RF)), removed_faces=int(remove.sum()), glb=str(out)))
        print(tag, list(objs), flush=True)

    build({}, "Ptx")
    sco = {a: json.loads((OUT2 / "obj" / f"score_{a}.json").read_text())["objects"] for a in ARMS}
    for a in ARMS:
        built = {nm: load_mesh(OUT2 / "obj" / nm / f"{a}.ply") for nm in NAMES if sco[a][nm].get("built")}
        build(built, f"{a}_all")
        acc = {nm: m for nm, m in built.items() if sco[a][nm]["accept"]}
        if acc:
            build(acc, f"{a}_acc")
    choice = {}
    for nm in NAMES:
        c = [(sco[a][nm]["a_gold_to_mesh"]["median_cm"], a) for a in ARMS if sco[a][nm]["accept"]]
        choice[nm] = min(c)[1] if c else "scan"
    final = {nm: load_mesh(OUT2 / "obj" / nm / f"{a}.ply") for nm, a in choice.items() if a != "scan"}
    build(final, "final")
    import shutil
    shutil.copy(OUT2 / "tex_121801_compo2_final.glb", OUT2 / "tex_121801_compo2.glb")
    wjson(OUT2 / "tex2/assembly.json", dict(made=now(), rules=__doc__, choice=choice, B_tx=info["B_tx"], hard=sorted(HARD)))
    print("choice", choice)


if __name__ == "__main__":
    main()

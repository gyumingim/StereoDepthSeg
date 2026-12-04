import sys, json, numpy as np, cv2
sys.path.insert(0, "/home/system/scanner/StereoDepthSeg-gsmap/scan3d/room1")
import r1_check as C
from r1_common import *
kf_all, T, K, W, H, vm = cams()
st = {r["n"]: r for r in json.loads((OUT / "s3d_out" / "stats_gaussian_mesh_fp32_ds1_tex.json").read_text())["results"]}
sc = {o["id"]: o for o in json.loads((SITE / "room1" / "scene_v1.json").read_text())["objects"]}
up = np.array(json.loads((OUT / "surfaces.json").read_text())["up"])
for oid in map(int, sys.argv[1:]):
    r = st[oid]; P = np.load(OUT / "objects" / f"obj_{oid:03d}_pts.npy").astype(float)
    ob = C.Obj(oid, r["glb"], P, up, T, K, W, H); M = np.array(sc[oid]["M_world_from_glb_rowmajor"])
    ci = int(np.nonzero(kf_all == r["kf"])[0][0]); Ms, _, _ = load_masks(SAM_FURN, r["kf"], W); Z, mt = ffs_load(r["kf"])
    ob_view = ob.view(M, ci, Ms[r["j"]] & vm, Z, mt & vm)
    # redo raster for image
    Tc = T[ci]; Minv = np.linalg.inv(M); o = np.repeat(Tc[:3, 3][None], len(ob.xs), 0); d = ob.dcam @ Tc[:3, :3].T
    import open3d as o3d
    rr = ob.sc.cast_rays(o3d.core.Tensor(np.concatenate([C.apply(Minv, o), d @ Minv[:3, :3].T], 1).astype(np.float32)))
    t = rr["t_hit"].numpy().reshape(H // 2, W // 2)
    im = cv2.imread(str(DUMP / "img" / f"{r['kf']:05d}.png"))[::2, ::2].copy()
    m = Ms[r["j"]][::2, ::2]; S = np.isfinite(t); zf = Z[::2, ::2]; v = mt[::2, ::2]
    im[m] = (0.5 * im[m] + [0, 0, 120]).astype(np.uint8)
    e = cv2.Canny(S.astype(np.uint8) * 255, 50, 100) > 0; im[e] = (0, 255, 0)
    front = S & v & (zf > t + 0.05); im[front] = (0.5 * im[front] + [120, 120, 0]).astype(np.uint8)
    cv2.imwrite(str(OUT / f"dbg_check_{oid:03d}.jpg"), im)
    dd = (zf - t)[S & v & m]; print(oid, ob_view["iou_vis"], "diff pct", np.percentile(dd, [10, 50, 90]).round(3), "mask px", m.sum(), "S", S.sum())

"""Export data for the web walkthrough viewer (site/walk.html), recording 121801.

CPU only, light (numpy + trimesh). Inputs are read, never written.
Outputs (into --out, the handoff site's walk/ folder):
  walk_data.json  capture points (subsampled BA keyframes, ba2 frame = splat/mesh world frame, y down),
                  floor / ceiling heights, a coarse top-down nav grid (floor height + walkable/obstacle),
                  the fitted floor/desk plane patches (compo_20261129) as a small overlay mesh
  gs_<n>k.splat   splat subset (top-n by opacity x footprint area) for phones

Pose convention (checked against svm_stills/stills.json viewpoints): cams.npz T = camera-to-world, OpenCV
camera (x right, y down, z forward): pos = T[:3,3], fwd = T[:3,2], up = -T[:3,1].

Run (Windows python, has trimesh):  python gsm_walk_export.py --out C:/Users/a3162/scan3d_handoff/site/walk
"""
import argparse, base64, json, os, time
import numpy as np
import trimesh

RUN = r'\\wsl.localhost\Ubuntu-22.04\home\system\scanner\StereoDepthSeg-gsmap\scan3d\runs'
CAMS = RUN + r'\gsmap_20261125_121801_v2\ba_partners2\run\dump_ba\cams.npz'
PLANES = RUN + r'\compo_20261129\planes\planes.npz'
PLANES_J = RUN + r'\compo_20261129\planes\planes.json'
SITE = r'C:\Users\a3162\scan3d_handoff\site'
MESH = SITE + r'\tex_121801_ffsonly2_tex.glb'
GEN = SITE + r'\gen_121801_unseen.glb'
SPLAT = SITE + r'\gs2d_121801_ffsonly2.splat'


def load_tris(path):
    s = trimesh.load(path)
    ms = [g.copy().apply_transform(s.graph.get(n)[0]) for n in s.graph.nodes_geometry for g in [s.geometry[s.graph.get(n)[1]]]]
    return trimesh.util.concatenate(ms)


def pick_capture_points(T, kf, n_max, min_d=0.3, min_ang=40.0):
    """Greedy in time order: keep a keyframe if no kept one is within min_d metres AND within min_ang degrees heading."""
    pos, fwd = T[:, :3, 3], T[:, :3, 2]
    keep = []
    for i in range(len(T)):
        ok = True
        for j in keep:
            if np.linalg.norm(pos[i] - pos[j]) < min_d:
                hi = np.array([fwd[i, 0], fwd[i, 2]]); hj = np.array([fwd[j, 0], fwd[j, 2]])
                c = hi @ hj / (np.linalg.norm(hi) * np.linalg.norm(hj) + 1e-9)
                if np.degrees(np.arccos(np.clip(c, -1, 1))) < min_ang:
                    ok = False; break
        if ok:
            keep.append(i)
    if len(keep) > n_max:                      # thin evenly in time if still too many
        keep = [keep[k] for k in np.linspace(0, len(keep) - 1, n_max).round().astype(int)]
    return keep


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--out', default=SITE + r'\walk')
    ap.add_argument('--cell', type=float, default=0.05)
    ap.add_argument('--n_cap', type=int, default=110)
    ap.add_argument('--splat_k', type=int, default=400)
    ap.add_argument('--samples', type=int, default=3_000_000)
    a = ap.parse_args()
    os.makedirs(a.out, exist_ok=True)
    t0 = time.time()
    c = np.load(CAMS)
    T, kf = c['T'], c['kf']
    pj = json.load(open(PLANES_J))
    fl = pj['planes']['floor']; n_f, d_f = np.array(fl['n']), fl['d']   # n.x + d = 0
    y_floor_plane = float(-d_f / n_f[1])                                # at x = z = 0

    # ---- mesh points -> nav grid
    rng = np.random.default_rng(0)
    M = load_tris(MESH); G = load_tris(GEN)
    pts, fi = trimesh.sample.sample_surface(M, a.samples, seed=0)
    nrm = M.face_normals[fi]
    gp, _ = trimesh.sample.sample_surface(G, 300_000, seed=1)
    lo = np.minimum(M.bounds[0], G.bounds[0]); hi = np.maximum(M.bounds[1], G.bounds[1])
    x0, z0 = lo[0] - 0.1, lo[2] - 0.1
    nx = int(np.ceil((hi[0] + 0.1 - x0) / a.cell)); nz = int(np.ceil((hi[2] + 0.1 - z0) / a.cell))
    cell = lambda P: (np.clip(((P[:, 0] - x0) / a.cell).astype(int), 0, nx - 1), np.clip(((P[:, 2] - z0) / a.cell).astype(int), 0, nz - 1))
    # floor reference per point: the fitted floor plane extended (slope ~2 %), then refined per cell
    yref = lambda P: -(d_f + n_f[0] * P[:, 0] + n_f[2] * P[:, 2]) / n_f[1]
    hgt = yref(pts) - pts[:, 1]                         # height above the plane (y down -> positive up)
    flo = (np.abs(hgt) < 0.12) & (np.abs(nrm[:, 1]) > 0.9)
    ix, iz = cell(pts[flo])
    fsum = np.zeros((nz, nx)); fcnt = np.zeros((nz, nx))
    np.add.at(fsum, (iz, ix), pts[flo, 1]); np.add.at(fcnt, (iz, ix), 1)
    obs = (hgt > 0.25) & (hgt < 1.85)
    ox, oz = cell(pts[obs]); ocnt = np.zeros((nz, nx)); np.add.at(ocnt, (oz, ox), 1)
    gh = yref(gp) - gp[:, 1]; gx, gz = cell(gp[(gh > 0.25) & (gh < 1.85)]); gcnt = np.zeros((nz, nx)); np.add.at(gcnt, (gz, gx), 1)
    dens = a.samples / M.area                           # samples per m^2 -> per-cell count for a vertical wall strip
    obstacle = (ocnt >= max(6, 0.04 * dens * a.cell * 1.6)) | (gcnt >= 3)
    has_floor = fcnt >= 2

    def dilate(m, r):
        o = m.copy()
        for dz in range(-r, r + 1):
            for dx in range(-r, r + 1):
                if dx * dx + dz * dz <= r * r:
                    o |= np.roll(np.roll(m, dz, 0), dx, 1)
        return o
    floor_near = dilate(has_floor, 4)                   # bridge 20 cm floor holes
    # floor height per cell: own mean, else plane
    xs = x0 + (np.arange(nx) + 0.5) * a.cell; zs = z0 + (np.arange(nz) + 0.5) * a.cell
    XX, ZZ = np.meshgrid(xs, zs)
    yplane = -(d_f + n_f[0] * XX + n_f[2] * ZZ) / n_f[1]
    yfl = np.where(has_floor, fsum / np.maximum(fcnt, 1), yplane)
    yfl = np.where(np.abs(yfl - yplane) < 0.12, yfl, yplane)
    # capture points
    keep = pick_capture_points(T, kf, a.n_cap)
    caps = []
    for i in keep:
        p, f, u = T[i, :3, 3], T[i, :3, 2], -T[i, :3, 1]
        cx, cz = cell(p[None])
        caps.append({'kf': int(kf[i]), 'pos': [round(float(v), 4) for v in p], 'fwd': [round(float(v), 4) for v in f],
                     'up': [round(float(v), 4) for v in u], 'floor_y': round(float(yfl[cz[0], cx[0]]), 4)})
    # every BA keyframe was physically walked by the phone: its footprint is walkable whatever the mesh says
    walked = np.zeros((nz, nx), bool)
    cx, cz = cell(T[:, :3, 3]); walked[cz, cx] = True
    walked = dilate(walked, 3)
    grid = np.zeros((nz, nx), np.uint8)                 # 0 unknown/outside, 1 walkable, 2 obstacle
    grid[floor_near] = 1
    grid[obstacle] = 2
    grid[walked] = 1
    # keep only floor connected to the walked path and within MAX_FROM_PATH of it (walls have gaps; stops walking out of the map)
    from scipy import ndimage
    path = np.zeros((nz, nx), bool); path[cz, cx] = True
    far = ndimage.distance_transform_edt(~path) * a.cell > 3.0
    lab, _ = ndimage.label(grid == 1)
    ok_lab = np.unique(lab[path & (lab > 0)])
    grid[(grid == 1) & (~np.isin(lab, ok_lab) | far)] = 0
    h_cap = np.array([c_['floor_y'] - c_['pos'][1] for c_ in caps])
    # ceiling: generated walls top = room top in this map
    y_ceil = float(G.bounds[0][1])

    # ---- plane patches (fitted floor/desk in the compo desk region)
    P = np.load(PLANES)
    pv, pf = P['V'].astype(np.float32), P['F'].astype(np.uint32)
    b64 = lambda arr: base64.b64encode(np.ascontiguousarray(arr).tobytes()).decode()
    data = {
        'made': time.strftime('%Y-%m-%d %H:%M:%S'),
        'script': 'scan3d/gsmap/gsm_walk_export.py',
        'inputs': {'cams': CAMS, 'mesh': MESH, 'gen': GEN, 'planes': PLANES, 'splat': SPLAT},
        'frame': 'ba2 world (= splat and mesh GLB frame), y down, metres',
        'n_kf': int(len(T)), 'captures': caps,
        'capture_height_above_floor_m': {'median': round(float(np.median(h_cap)), 3), 'min': round(float(h_cap.min()), 3), 'max': round(float(h_cap.max()), 3)},
        'floor_plane': {'n': [float(v) for v in n_f], 'd': float(d_f), 'y_at_origin': y_floor_plane},
        'ceiling_y': y_ceil, 'room_height_m': round(y_floor_plane - y_ceil, 3),
        'grid': {'x0': x0, 'z0': z0, 'cell': a.cell, 'nx': nx, 'nz': nz,
                 'code_b64': b64(grid), 'floor_y_mm_b64': b64((yfl * 1000).round().astype(np.int16)),
                 'rule': 'obstacle = mesh samples 0.25-1.85 m above the floor plane, or generated walls; walkable = floor samples within 20 cm, plus 15 cm around every BA keyframe, connected to the walked path and within 3 m of it'},
        'planes': {'V_b64': b64(pv), 'F_b64': b64(pf), 'nv': int(len(pv)), 'nf': int(len(pf)), 'src': 'compo_20261129 floor + desk_top patches'},
        'bounds': {'min': lo.tolist(), 'max': hi.tolist()},
    }
    # ---- splat subset (antimatter15 .splat: 32 B = pos 3f, scale 3f, rgba 4u8, rot 4u8)
    raw = np.fromfile(SPLAT, np.uint8).reshape(-1, 32)
    sc = raw[:, 12:24].copy().view(np.float32)
    al = raw[:, 27].astype(np.float32) / 255
    s2 = np.sort(sc, 1)
    imp = al * s2[:, 1] * s2[:, 2]
    k = min(len(raw), a.splat_k * 1000)
    sel = np.sort(np.argpartition(-imp, k - 1)[:k])
    fn = f'gs_{a.splat_k}k.splat'
    raw[sel].tofile(os.path.join(a.out, fn))
    data['splat_lite'] = {'file': 'walk/' + fn, 'n': int(k), 'of': int(len(raw)), 'rule': 'top-n by alpha x (two largest scales product)'}
    json.dump(data, open(os.path.join(a.out, 'walk_data.json'), 'w'), separators=(',', ':'))
    print(json.dumps({k_: data[k_] for k_ in ('n_kf', 'capture_height_above_floor_m', 'ceiling_y', 'room_height_m', 'floor_plane')}, indent=1))
    print('captures', len(caps), 'grid', nx, nz, 'walkable', int((grid == 1).sum()), 'obstacle', int((grid == 2).sum()), 'time', round(time.time() - t0, 1))


if __name__ == '__main__':
    main()

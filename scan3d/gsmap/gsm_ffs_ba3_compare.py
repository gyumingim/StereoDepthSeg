"""c05b3r step 1 numbers: ffsonly_ba3 (FFS on final BA2) vs ffsonly_ba2 (old). Writes ffsonly_ba3/compare_ba3.json."""
import numpy as np, os, json, glob, sys, time
V = os.path.expanduser('~/scanner/StereoDepthSeg-gsmap/scan3d/runs/gsmap_20261125_121801_v2/')
N3 = V + 'ffsonly_ba3/'
res = dict(made=time.strftime('%F %T'))
P2 = np.load(V + 'ba_partners2/poses_all.npz'); C2 = {int(f): T[:3, 3] for f, T in zip(P2['frames'], P2['T'])}
W = np.load(N3 + 'wide_poses.npz'); CW = {int(f): T[:3, 3] for f, T in zip(W['frames'], W['T'])}; SW = {int(f): str(s) for f, s in zip(W['frames'], W['src'])}
q = lambda r: dict(n=len(r), p5_50_95=np.round(np.percentile(r, [5, 50, 95]), 4).tolist(), iqr=np.round(np.percentile(r, [25, 75]), 4).tolist()) if len(r) else None
# ---- baseline ratios new / old per pair, and BA2-centre distance / B_used
br = {}
for nm, dn, do in [('pairs2', 'ffs_pairs2/pairs', 'ba_partners/ffs_pairs2/pairs'), ('pairs3', 'ffs_pairs3/extra', 'ba_partners/ffs_pairs3/extra'), ('wide', 'wide', 'ffsonly_ba/wide')]:
    rn, rba, rba_old, rv = [], [], [], []
    for fn in sorted(glob.glob(N3 + dn + '/*.npz')):
        k = int(os.path.basename(fn)[:5]); a = np.load(fn); fo = V + do + '/' + os.path.basename(fn)
        if not os.path.exists(fo):
            continue
        b = np.load(fo); ob = {int(p): B for p, B in zip(b['partner'], b['B'])}
        for B, p in zip(a['B'], a['partner']):
            p = int(p)
            if p in ob:
                rn.append(B / ob[p])
                if nm == 'wide' and SW.get(p) != 'ba':
                    rv.append(B / ob[p])
            if k in C2 and p in C2:
                rba.append(np.linalg.norm(C2[k] - C2[p]) / B)
            if p in ob and k in C2 and p in C2:
                rba_old.append(np.linalg.norm(C2[k] - C2[p]) / ob[p])
    br[nm] = dict(B_new_over_B_old=q(rn), BA2_centre_over_B_new=q(rba), BA2_centre_over_B_old=q(rba_old))
    if nm == 'wide':
        br[nm]['vio_anchored_B_new_over_old'] = q(rv); br[nm]['pose_src'] = {s: int(sum(1 for f in W['src'] if str(f) == s)) for s in set(W['src'].tolist())}
res['baseline'] = br
# ---- coverage (F == 1) old vs new
c = np.load(V + 'ba_partners2/run/dump_ba/cams.npz'); kf = c['kf']; T = c['T']; K = c['Kr']; Wd, H = c['size']
tg = set(int(f) for f in kf if not os.path.exists(V + f'ffsonly_ba/wide/{int(f):05d}.npz'))
cov = {}
for nm, d in [('old_ffsonly_ba2', 'ffsonly_ba2/fused'), ('new_ffsonly_ba3', 'ffsonly_ba3/fused')]:
    v = np.array([float((np.load(V + d + f'/{int(f):05d}.npz')['F'] == 1).mean()) for f in kf]); m = np.array([int(f) in tg for f in kf])
    cov[nm] = dict(all=round(100 * v.mean(), 2), nontarget=round(100 * v[~m].mean(), 2), target=round(100 * v[m].mean(), 2), kf_with_depth=int((v > 0).sum()))
res['coverage_pct'] = cov
# ---- multi-view scale consistency (= scratchpad scale/mv.py metric), same candidate pair list for both
fx, fy, cx, cy = K[0, 0], K[1, 1], K[0, 2], K[1, 2]; ss = np.arange(0.85, 1.15001, 0.0025)


def mv(d, cands, nmax=150):
    cache = {}

    def load(i):
        if i not in cache:
            z = np.load(V + d + f'/{int(kf[i]):05d}.npz'); Z = z['Z'].astype(np.float64); Z[z['F'] != 1] = np.nan; cache[i] = Z
        return cache[i]
    rng = np.random.default_rng(0); out = {}
    for i, j in cands:
        if len(out) >= nmax:
            break
        Zi = load(i); Zj = load(j); v, u = np.nonzero(np.isfinite(Zi))
        if len(u) < 3000:
            continue
        sel = rng.choice(len(u), min(20000, len(u)), replace=False); u = u[sel]; v = v[sel]; z = Zi[v, u]
        ray = np.stack([(u - cx) / fx, (v - cy) / fy, np.ones_like(z)], 1); Tji = np.linalg.inv(T[j]) @ T[i]; R = Tji[:3, :3]; t = Tji[:3, 3]
        cost, nin = [], []
        for s in ss:
            X = (R @ (ray * (s * z)[:, None]).T).T + t; ok = X[:, 2] > 0.1
            uj = np.round(fx * X[:, 0] / X[:, 2] + cx).astype(int); vj = np.round(fy * X[:, 1] / X[:, 2] + cy).astype(int); ok &= (uj >= 0) & (uj < Wd) & (vj >= 0) & (vj < H)
            zt = np.full(len(z), np.nan); zt[ok] = Zj[vj[ok], uj[ok]] * s; m = np.isfinite(zt); r = np.log(X[m, 2] / zt[m])
            cost.append(np.mean(np.minimum(np.abs(r), 0.05)) if m.sum() > 500 else np.inf); nin.append(m.sum())
        cost = np.array(cost)
        if not np.isfinite(cost).any() or min(nin) < 500:
            continue
        k = int(np.argmin(cost)); out[(i, j)] = dict(s=float(ss[k]), edge=bool(k in (0, len(ss) - 1)), c1=float(cost[int(np.argmin(np.abs(ss - 1)))]), cmin=float(cost[k]))
    return out


N = len(kf); cands = [(i, i + d) for d in (3, 6, 12) for i in range(0, N - d)]; np.random.default_rng(0).shuffle(cands)
mo = mv('ffsonly_ba2/fused', cands, 400); mn = mv('ffsonly_ba3/fused', cands, 400)
common = [p for p in cands if p in mo and p in mn and not mo[p]['edge'] and not mn[p]['edge']][:150]
first150 = lambda o: [p for p in cands if p in o][:150]
mvr = {}
for nm, o in (('old', mo), ('new', mn)):
    g = [o[p] for p in first150(o) if not o[p]['edge']]; s = np.array([x['s'] for x in g]); sc = np.array([o[p]['s'] for p in common])
    mvr[nm] = dict(first150=dict(n=len(s), s_med=round(float(np.median(s)), 4), iqr=np.round(np.percentile(s, [25, 75]), 4).tolist(), p10_90=np.round(np.percentile(s, [10, 90]), 4).tolist(),
                                 cost_s1_med=round(float(np.median([x['c1'] for x in g])), 5)),
                   common=dict(n=len(sc), s_med=round(float(np.median(sc)), 4), iqr=np.round(np.percentile(sc, [25, 75]), 4).tolist(), p10_90=np.round(np.percentile(sc, [10, 90]), 4).tolist(),
                               abs_dev_from_1_med=round(float(np.median(np.abs(sc - 1))), 4), cost_s1_med=round(float(np.median([o[p]['c1'] for p in common])), 5)))
res['mv_scale'] = mvr
res['mv_note'] = 'scale/mv.py metric: best scale s aligning view i depth to view j depth (d = 3/6/12 kf apart, cost = mean min(|log ratio|,0.05)), poses = BA2 dump; old and new judged with the same BA2 poses'
json.dump(res, open(N3 + 'compare_ba3.json', 'w'), indent=1)
print(json.dumps(res, indent=1))

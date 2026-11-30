"""realism c28: rolling-shutter correction of the input photos. Spec: runs/realism_20261129/c28/GATE.md (STAGE A only here).

Model (gate): row v of the WxH (960x540) undistorted training photo was read at
    t_v = t_mid + (v / (H - 1) - 0.5) * skew * s,   skew = rolling_shutter_skew_ns (6.54075 ms), s in {1.0, 0.75, -1.0}.
Rotation-only correction: each row is re-projected to the camera orientation at t_mid,
    x_out = K R_row K^-1 x_in,   R_row = R_mid^T R(t_v) = exp([theta(t_v)]),  theta(t) = int_{t_mid}^{t} omega_cam dt,
omega_cam = Rcd @ omega_device (gyro, imu.csv type 4, device->camera rotation from the c25 Procrustes fit, re-fitted by the same code).
Integration: trapezoid over the ~499 Hz samples, gyro linearly interpolated at the end points (exact integral of the piecewise-linear rate).
Applied as one inverse warp per image (bilinear for photos, nearest for depth); the inverse is solved per output pixel by fixed-point
iteration on the input row (R depends on the INPUT row).
Approximation stated: the training photos are already undistorted to Kr; the row-time model is applied on the undistorted image rows.

Usage:  python realism/r_c28_rs.py selftest | stagea
"""
import csv, json, sys, time
from pathlib import Path
import numpy as np
import cv2

sys.path.insert(0, str(Path(__file__).resolve().parent))
import r_c25_rs as c25   # paths (REC, DUMP, POSES, R) and so3_log from the c25 worker

cv2.setNumThreads(1)
ROOT = c25.ROOT; REC = c25.REC; DUMP = c25.DUMP; R = c25.R
FUSED = ROOT / "runs/gsmap_20261125_121801_v2/ffsonly_ba2/fused"
HOLD = R / "ruler_v2/hold_frames.txt"
RS_JSON = R / "c25/rs.json"
OUTD = R / "c28"
GRID_C, GRID_R = 6, 4
MIN_VALID = 0.60
MIN_RESP = 0.10
VARIANTS = dict(U=None, C1=1.0, C075=0.75, N=-1.0)


# ------------------------------------------------------------------ data (lazy, cached)
_D = {}


def _frames():
    if "fr" not in _D:
        fr = list(csv.DictReader(open(REC / "frames_cam5.csv")))
        _D["tmid"] = {int(r["frame_idx"]): int(r["t_mid_ns"]) for r in fr}
        _D["skew"] = {int(r["frame_idx"]): float(r["rolling_shutter_skew_ns"]) for r in fr}
        _D["fr"] = True
    return _D["tmid"], _D["skew"]


def _gyro():
    """(t_ns int64 sorted, omega_device (n,3) rad/s) from imu.csv type 4."""
    if "g" not in _D:
        gt, gw = [], []
        with open(REC / "imu.csv") as f:
            rd = csv.reader(f); next(rd)
            for r in rd:
                if r[0] == "4": gt.append(int(r[1])); gw.append([float(r[2]), float(r[3]), float(r[4])])
        gt = np.array(gt, np.int64); gw = np.array(gw); o = np.argsort(gt, kind="stable")
        _D["g"] = (gt[o], gw[o])
    return _D["g"]


def _Rcd():
    """device -> camera rotation (cam = Rcd @ dev), the c25 Procrustes fit (read from c25/rs.json)."""
    if "Rcd" not in _D:
        _D["Rcd"] = np.array(json.load(open(RS_JSON))["orientation"]["gyro_device_to_cam_R"], float)
    return _D["Rcd"]


def _cams():
    if "cams" not in _D:
        c = np.load(DUMP / "cams.npz")
        W, H = [int(v) for v in c["size"]]
        mx, my = cv2.initUndistortRectifyMap(c["K"], c["dist"], None, c["Kr"], (W, H), cv2.CV_32FC1)
        vm = ((mx >= 0) & (mx <= W - 1) & (my >= 0) & (my <= H - 1)).astype(np.uint8)
        vmask = cv2.erode(vm, np.ones((7, 7), np.uint8)).astype(bool)   # same border mask as gsmap/gsm_train.py
        _D["cams"] = dict(kf=c["kf"].astype(int), T=c["T"].astype(float), Kr=c["Kr"].astype(float), W=W, H=H, vmask=vmask)
    return _D["cams"]


# ------------------------------------------------------------------ rotation model
def rodrigues(th):
    """th (..., 3) rotation vectors -> (..., 3, 3) rotation matrices."""
    th = np.asarray(th, float); a = np.linalg.norm(th, axis=-1)[..., None, None]
    k = np.where(a[..., 0] > 1e-12, th / np.maximum(a[..., 0], 1e-300), 0.0)
    Kx = np.zeros(th.shape[:-1] + (3, 3))
    Kx[..., 0, 1], Kx[..., 0, 2], Kx[..., 1, 2] = -k[..., 2], k[..., 1], -k[..., 0]
    Kx[..., 1, 0], Kx[..., 2, 0], Kx[..., 2, 1] = k[..., 2], -k[..., 1], k[..., 0]
    I = np.broadcast_to(np.eye(3), Kx.shape)
    return I + np.sin(a) * Kx + (1 - np.cos(a)) * (Kx @ Kx)


def integrate_rate(t_query_ns, t0_ns, gt, w):
    """theta(t) = int_{t0}^{t} w dt for each t in t_query_ns (rad); w (n,3) piecewise linear in time between samples gt,
    trapezoid over the samples with the end points linearly interpolated (exact for the piecewise-linear rate)."""
    tf = (gt - gt[0]).astype(float) * 1e-9
    C = np.concatenate([np.zeros((1, 3)), np.cumsum(0.5 * (w[1:] + w[:-1]) * np.diff(tf)[:, None], 0)])

    def F(t):   # integral from tf[0] to t (t in s on the tf clock)
        t = np.atleast_1d(np.asarray(t, float)); k = np.clip(np.searchsorted(tf, t, "right") - 1, 0, len(tf) - 2)
        wt = np.stack([np.interp(t, tf, w[:, j]) for j in range(3)], -1)
        return C[k] + (t - tf[k])[:, None] * 0.5 * (w[k] + wt)
    tq = (np.asarray(t_query_ns, np.int64) - gt[0]).astype(float) * 1e-9
    return F(tq) - F(np.array([(t0_ns - gt[0]) * 1e-9]))


def row_thetas(frame_id, s, H, pad=64, gyro=None, Rcd=None, t_mid=None, skew_ns=None):
    """Rotation vectors (camera frame) R_mid^T R(t_v) for rows v = -pad .. H-1+pad (rad). Returns (rows, theta (n,3))."""
    tmid_d, skew_d = _frames()
    t_mid = tmid_d[frame_id] if t_mid is None else t_mid
    skew_ns = skew_d[frame_id] if skew_ns is None else skew_ns
    gt, gw = _gyro() if gyro is None else gyro
    Rcd = _Rcd() if Rcd is None else Rcd
    rows = np.arange(-pad, H + pad, dtype=float)
    tv = t_mid + np.round((rows / (H - 1) - 0.5) * skew_ns * s).astype(np.int64)
    th = integrate_rate(tv, t_mid, gt, gw @ Rcd.T)
    return rows, th


def inverse_map(rows, th, K, W, H, iters=4):
    """Inverse map (map_x, map_y float32) for x_out = K exp(th(v_in)) K^-1 x_in: for each output pixel find x_in.
    Fixed point on the input row v_in (start v_out)."""
    Ki = np.linalg.inv(K)
    u, v = np.meshgrid(np.arange(W, dtype=float), np.arange(H, dtype=float))
    ray = np.stack([u, v, np.ones_like(u)], -1) @ Ki.T                      # (H,W,3) output rays
    vin = v.copy()
    for _ in range(iters):
        t = np.stack([np.interp(vin, rows, th[:, j]) for j in range(3)], -1)
        Rm = rodrigues(t)                                                      # (H,W,3,3)
        rin = np.einsum("hwji,hwj->hwi", Rm, ray)                              # R^T ray
        p = rin @ K.T; xin = p[..., 0] / p[..., 2]; vin_new = p[..., 1] / p[..., 2]
        vin = vin_new
    return xin.astype(np.float32), vin.astype(np.float32)


def remap(img, mx, my, kind):
    interp = cv2.INTER_LINEAR if kind == "photo" else cv2.INTER_NEAREST
    return cv2.remap(img, mx, my, interp, borderMode=cv2.BORDER_CONSTANT, borderValue=0)


def warp_maps(frame_id, s, **kw):
    c = _cams(); rows, th = row_thetas(frame_id, s, c["H"], **kw)
    return inverse_map(rows, th, c["Kr"], c["W"], c["H"])


def warp(img, frame_id, s, kind, maps=None, **kw):
    """Rolling-shutter correction of one 960x540 training image (photo: bilinear; depth / masks: nearest, values unchanged).
    s = readout-time scale (1.0, 0.75, -1.0 wrong-sign control). kw: gyro=(t_ns, w_dev), Rcd, t_mid, skew_ns overrides (tests)."""
    mx, my = warp_maps(frame_id, s, **kw) if maps is None else maps
    return remap(img, mx, my, kind)


# ------------------------------------------------------------------ self-test
def _compose(m1, m2):
    """out2 = out1 o m2, out1 = in o m1 -> total map m1(m2(q))."""
    mx1, my1 = m1; mx2, my2 = m2
    X = cv2.remap(mx1, mx2, my2, cv2.INTER_LINEAR, borderMode=cv2.BORDER_REPLICATE)
    Y = cv2.remap(my1, mx2, my2, cv2.INTER_LINEAR, borderMode=cv2.BORDER_REPLICATE)
    return X, Y


def selftest(frame_id=None):
    c = _cams(); W, H, K = c["W"], c["H"], c["Kr"]
    tmid_d, skew_d = _frames(); gt, gw = _gyro(); Rcd = _Rcd()
    if frame_id is None:
        per = json.load(open(RS_JSON))["keyframes"]["per_kf"]; frame_id = max(per, key=lambda r: r["gyro"]["shift_px"])["frame"]
    out = dict(frame=int(frame_id))
    u, v = np.meshgrid(np.arange(W, dtype=np.float32), np.arange(H, dtype=np.float32))
    inner = (slice(20, H - 20), slice(20, W - 20))
    # (1) zero-rate frame -> identity warp
    gz = (gt, np.zeros_like(gw))
    mx, my = warp_maps(frame_id, 1.0, gyro=gz)
    rng = np.random.default_rng(0); img = rng.integers(0, 255, (H, W, 3), dtype=np.uint8)
    out["zero_rate_map_maxdev_px"] = float(max(np.abs(mx - u).max(), np.abs(my - v).max()))
    out["zero_rate_img_identical"] = bool(np.array_equal(warp(img, frame_id, 1.0, "photo", gyro=gz), img))
    # (2) constant-rate gyro (the frame's own rate at t_mid, held constant): s=1 then s=-1 -> theta(-tau) = -theta(tau) exactly
    w_mid = np.array([np.interp(tmid_d[frame_id], gt, gw[:, j]) for j in range(3)])
    gc = (gt, np.broadcast_to(w_mid, gw.shape).copy())
    m1 = warp_maps(frame_id, 1.0, gyro=gc); mm1 = warp_maps(frame_id, -1.0, gyro=gc)
    X, Y = _compose(m1, mm1); d = np.hypot(X - u, Y - v)[inner]
    out["const_rate_dps"] = float(np.degrees(np.linalg.norm(Rcd @ w_mid)))
    out["const_rate_s1_then_sm1_dev_px"] = dict(max=float(d.max()), median=float(np.median(d)), p99=float(np.percentile(d, 99)))
    out["const_rate_s1_warp_disp_px"] = dict(max=float(np.hypot(m1[0] - u, m1[1] - v).max()))
    # (3) real gyro: s=1 then s=-1 (rates vary in time -> not an exact inverse; informative) and s=1 then the exact inverse
    #     with the same per-row rotations transposed (rows indexed by the s=1 output row) -> tests the inverse solver.
    m1r = warp_maps(frame_id, 1.0); mm1r = warp_maps(frame_id, -1.0)
    X, Y = _compose(m1r, mm1r); d = np.hypot(X - u, Y - v)[inner]
    out["real_gyro_s1_warp_disp_px"] = dict(max=float(np.hypot(m1r[0] - u, m1r[1] - v).max()),
                                            median=float(np.median(np.hypot(m1r[0] - u, m1r[1] - v))))
    out["real_gyro_s1_then_sm1_dev_px"] = dict(max=float(d.max()), median=float(np.median(d)), p99=float(np.percentile(d, 99)))
    rows, th = row_thetas(frame_id, 1.0, H)
    # forward map of the s=1 model at pixel grid (x_in -> x_out), then sample it at the inverse map: should give back the grid
    t = th[64:64 + H]; Rm = rodrigues(t)[:, None]                              # per input row
    ray = np.stack([u, v, np.ones_like(u)], -1).astype(float) @ np.linalg.inv(K).T
    p = np.einsum("hwij,hwj->hwi", np.broadcast_to(Rm, (H, W, 3, 3)), ray) @ K.T
    fx_, fy_ = (p[..., 0] / p[..., 2]).astype(np.float32), (p[..., 1] / p[..., 2]).astype(np.float32)
    X, Y = _compose((fx_, fy_), m1r)   # forward(inverse(q)) = q
    d = np.hypot(X - u, Y - v)[inner]
    out["real_gyro_forward_of_inverse_dev_px"] = dict(max=float(d.max()), median=float(np.median(d)))
    ok = out["zero_rate_map_maxdev_px"] < 1e-4 and out["zero_rate_img_identical"] and out["const_rate_s1_then_sm1_dev_px"]["max"] < 0.05
    out["pass_lt_0p05px"] = bool(ok)
    return out


# ------------------------------------------------------------------ stage A
def select_frames():
    c = _cams(); kf = c["kf"].tolist(); pos = {f: i for i, f in enumerate(kf)}
    hold = set(int(x) for x in HOLD.read_text().split())
    per = json.load(open(RS_JSON))["keyframes"]["per_kf"]
    sh = {int(r["frame"]): float(r["gyro"]["shift_px"]) for r in per}
    cand = [f for f in kf if f not in hold and pos[f] + 1 < len(kf)]   # trained keyframes that have a next keyframe
    desc = sorted(cand, key=lambda f: -sh[f]); asc = sorted(cand, key=lambda f: sh[f])
    top, bot = desc[:120], asc[:120]
    fast = top[::3][:40]; slow = bot[::6][:20]
    mk = lambda L: [dict(i=int(f), j=int(kf[pos[f] + 1]), shift_px_i=sh[f], shift_px_j=sh[kf[pos[f] + 1]]) for f in L]
    return dict(made=time.strftime("%Y-%m-%d %H:%M:%S"), gate=str(R / "c28/GATE.md"),
                rule="trained keyframes (not in ruler_v2/hold_frames.txt, having a next keyframe) ranked by c25 gyro shift_px; "
                     "fast = every 3rd of the top 120 (40), slow = every 6th of the 120 smallest (20); j = next keyframe in keyframe order",
                inputs=dict(rs=str(RS_JSON), hold=str(HOLD), cams=str(DUMP / "cams.npz")),
                n_candidates=len(cand), fast=mk(fast), slow=mk(slow))


def _gray(img):
    return cv2.cvtColor(img, cv2.COLOR_BGR2GRAY).astype(np.float32)


def _yaw_rate(f):
    """camera-frame rate (rad/s) = mean over the readout window [t_mid - skew/2, t_mid + skew/2] (c25 convention)."""
    tmid_d, skew_d = _frames(); gt, gw = _gyro()
    ts = np.linspace(tmid_d[f] - skew_d[f] / 2, tmid_d[f] + skew_d[f] / 2, 17)
    w = np.array([np.interp(ts, gt.astype(float), gw[:, j]) for j in range(3)]).mean(1)
    return _Rcd() @ w


def measure_pair(fi, fj, s):
    c = _cams(); W, H, K, T = c["W"], c["H"], c["Kr"], c["T"]; pos = {f: n for n, f in enumerate(c["kf"].tolist())}
    Ii = cv2.imread(str(DUMP / "img" / f"{fi:05d}.png")); Ij = cv2.imread(str(DUMP / "img" / f"{fj:05d}.png"))
    z = np.load(FUSED / f"{fi:05d}.npz"); Z = z["Z"].astype(np.float32); Fm = ((z["F"] == 1) & c["vmask"]).astype(np.uint8)
    vj = c["vmask"].astype(np.uint8)
    if s is not None:
        mi = warp_maps(fi, s); mj = warp_maps(fj, s)
        Ii = warp(Ii, fi, s, "photo", maps=mi); Z = warp(Z, fi, s, "depth", maps=mi); Fm = warp(Fm, fi, s, "depth", maps=mi)
        Ij = warp(Ij, fj, s, "photo", maps=mj); vj = warp(vj, fj, s, "depth", maps=mj)
    valid = (Fm > 0) & (Z > 0) & np.isfinite(Z)
    # reproject i into j with depth i (backward form: sample photo j where the depth-i points of frame i project)
    u, v = np.meshgrid(np.arange(W, dtype=float), np.arange(H, dtype=float))
    Xc = np.stack([(u - K[0, 2]) / K[0, 0] * Z, (v - K[1, 2]) / K[1, 1] * Z, Z], -1)
    Tji = np.linalg.inv(T[pos[fj]]) @ T[pos[fi]]
    Xj = Xc @ Tji[:3, :3].T + Tji[:3, 3]
    zj = Xj[..., 2]; okz = zj > 1e-3
    pu = np.where(okz, K[0, 0] * Xj[..., 0] / np.maximum(zj, 1e-3) + K[0, 2], -1).astype(np.float32)
    pv = np.where(okz, K[1, 1] * Xj[..., 1] / np.maximum(zj, 1e-3) + K[1, 2], -1).astype(np.float32)
    Jin = cv2.remap(_gray(Ij), pu, pv, cv2.INTER_LINEAR, borderMode=cv2.BORDER_CONSTANT, borderValue=0)
    vjin = cv2.remap(vj, pu, pv, cv2.INTER_NEAREST, borderMode=cv2.BORDER_CONSTANT, borderValue=0) > 0
    valid &= okz & vjin
    Gi = _gray(Ii)
    pw, ph = W // GRID_C, H // GRID_R
    win = cv2.createHanningWindow((pw, ph), cv2.CV_32F)
    cells = []
    for r in range(GRID_R):
        for cc in range(GRID_C):
            sl = (slice(r * ph, (r + 1) * ph), slice(cc * pw, (cc + 1) * pw))
            m = valid[sl]; fr = float(m.mean())
            rec = dict(row=r, col=cc, valid_frac=round(fr, 3))
            if fr >= MIN_VALID:
                a = Gi[sl].copy(); b = Jin[sl].copy()
                a[~m] = a[m].mean(); b[~m] = b[m].mean()
                (dx, dy), resp = cv2.phaseCorrelate(a, b, win)   # shift of b (j reprojected) relative to a (i)
                rec.update(dx=float(dx), dy=float(dy), resp=float(resp), used=bool(resp >= MIN_RESP))
            else:
                rec["used"] = False
            cells.append(rec)
    used = [q for q in cells if q["used"]]
    top = [q for q in used if q["row"] == 0]; bot = [q for q in used if q["row"] == GRID_R - 1]
    res = dict(n_used=len(used), n_top=len(top), n_bot=len(bot), cells=cells)
    if used:
        res["all_med_abs"] = float(np.median([np.hypot(q["dx"], q["dy"]) for q in used]))
        res["all_med_abs_x"] = float(np.median([abs(q["dx"]) for q in used])); res["all_med_abs_y"] = float(np.median([abs(q["dy"]) for q in used]))
    if top and bot:
        sx = float(np.median([q["dx"] for q in top]) - np.median([q["dx"] for q in bot]))
        sy = float(np.median([q["dy"] for q in top]) - np.median([q["dy"] for q in bot]))
        res.update(tb_x_signed=sx, tb_y_signed=sy, tb_x=abs(sx), tb_y=abs(sy))
    return res


def stagea():
    t0 = time.time()
    OUTD.mkdir(parents=True, exist_ok=True)
    sel = select_frames()
    (OUTD / "stageA_frames.json").write_text(json.dumps(sel, indent=1))   # written FIRST, before measuring
    print(f"wrote {OUTD / 'stageA_frames.json'}: fast {len(sel['fast'])} slow {len(sel['slow'])}", flush=True)
    st = selftest()
    print("selftest", json.dumps(st), flush=True)
    pairs = {}
    for setname in ("fast", "slow"):
        out = []
        for p in sel[setname]:
            fi, fj = p["i"], p["j"]; wi, wj = _yaw_rate(fi), _yaw_rate(fj)
            rec = dict(p, rate_cam_i=wi.tolist(), rate_cam_j=wj.tolist(), yaw_rate_diff=float(wi[1] - wj[1]),
                       pitch_rate_diff=float(wi[0] - wj[0]), variants={})
            for vn, s in VARIANTS.items():
                rec["variants"][vn] = measure_pair(fi, fj, s)
            out.append(rec)
            vv = rec["variants"]
            print(f"{setname} {fi}->{fj} yawd {rec['yaw_rate_diff']:+.3f} " + " ".join(
                f"{k}:tbx={vv[k].get('tb_x', np.nan):.2f}/n{vv[k]['n_used']}" for k in VARIANTS), flush=True)
        pairs[setname] = out
    summ = {}
    for setname, out in pairs.items():
        summ[setname] = {}
        for vn in VARIANTS:
            ok = [r["variants"][vn] for r in out if "tb_x" in r["variants"][vn]]
            al = [r["variants"][vn]["all_med_abs"] for r in out if "all_med_abs" in r["variants"][vn]]
            summ[setname][vn] = dict(n_pairs_tb=len(ok), n_pairs_any=len(al),
                                     med_tb_x=float(np.median([q["tb_x"] for q in ok])) if ok else None,
                                     med_tb_y=float(np.median([q["tb_y"] for q in ok])) if ok else None,
                                     med_all_abs=float(np.median(al)) if al else None)
    ratios = {vn: {k: (summ["fast"][vn][k] / summ["fast"]["U"][k] if summ["fast"]["U"][k] else None)
                   for k in ("med_tb_x", "med_tb_y", "med_all_abs")} for vn in VARIANTS}
    sig = {}
    for setname in ("fast", "slow", "both"):
        rr = pairs["fast"] + pairs["slow"] if setname == "both" else pairs[setname]
        xs = [(r["yaw_rate_diff"], r["variants"]["U"]["tb_x_signed"]) for r in rr if "tb_x_signed" in r["variants"]["U"]]
        sig[setname] = dict(n=len(xs), pearson=float(np.corrcoef(np.array(xs).T)[0, 1]) if len(xs) > 2 else None)
        for vn in ("C1", "C075", "N"):
            xv = [(r["yaw_rate_diff"], r["variants"][vn]["tb_x_signed"]) for r in rr if "tb_x_signed" in r["variants"][vn]]
            sig[setname][f"pearson_{vn}"] = float(np.corrcoef(np.array(xv).T)[0, 1]) if len(xv) > 2 else None
        if len(xs) > 2:   # slope px per rad/s, and the model prediction skew * fx
            a = np.array(xs); sig[setname]["slope_px_per_radps_U"] = float(np.polyfit(a[:, 0], a[:, 1], 1)[0])
    c = _cams(); sig["model_slope_px_per_radps_abs"] = float(6.54075e-3 * c["Kr"][0, 0])
    res = dict(made=time.strftime("%Y-%m-%d %H:%M:%S"), script="realism/r_c28_rs.py stagea", gate=str(R / "c28/GATE.md") + " STAGE A",
               runtime_s=None,
               inputs=dict(dump=str(DUMP), fused=str(FUSED), rec=str(REC), imu=str(REC / "imu.csv"), frames=str(REC / "frames_cam5.csv"),
                           rs=str(RS_JSON), frames_list=str(OUTD / "stageA_frames.json"), hold=str(HOLD)),
               params=dict(grid=[GRID_C, GRID_R], patch_px=[c["W"] // GRID_C, c["H"] // GRID_R], min_valid_depth=MIN_VALID,
                           min_response=MIN_RESP, variants=VARIANTS, skew_ns=_frames()[1][sel["fast"][0]["i"]],
                           Rcd=_Rcd().tolist()),
               selftest=st, summary=summ, ratios_fast_vs_U=ratios, signature_corr_yawdiff_vs_signed_tbx=sig,
               assumptions=[
                   "row-time model applied on the UNDISTORTED 960x540 rows (training photos are undistorted to Kr; the sensor rows are the "
                   "distorted rows) - approximation.",
                   "row 0 (top) is read first; time t_v = t_mid + (v/(H-1) - 0.5) * skew * s, t_mid = frames_cam5.csv t_mid_ns; gyro and frame "
                   "timestamps on the same clock, no gyro-camera time offset; skew = rolling_shutter_skew_ns (6.54075 ms).",
                   "device->camera axes = c25 Procrustes fit (c25/rs.json orientation.gyro_device_to_cam_R); gyro rate taken as body-frame.",
                   "rotation-only; theta(t) = integral of the camera-frame rate vector (trapezoid, end points interpolated) mapped by exp(); "
                   "the non-commutativity of the product over ~3 ms is ignored. Rotation R_row = R_mid^T R(t_v) (BA T = cam->world).",
                   "inverse warp solved by 4 fixed-point iterations on the input row; rows outside the image use extrapolated row times (64-row pad).",
                   "depth warped with nearest and its VALUES are not changed by the rotation (Z change ~1e-3 relative); depth validity = fused F==1 "
                   "(FFS) and the gsm_train border mask (eroded 7x7), warped nearest with the depth.",
                   "reprojection implemented in backward form: for every valid depth-i pixel of (warped) frame i, the BA poses (cam->world) "
                   "and Kr give its position in frame j, and (warped) photo j is sampled there (bilinear); patches are on a 6x4 grid of "
                   "frame i (160x135 px); phase correlation between gray photo i and the reprojected j (shift of j relative to i); "
                   "invalid pixels in a patch set to that patch's valid mean before the Hanning window; no occlusion test.",
                   "BA poses and the FFS depth were estimated from uncorrected frames (gate's named limit) and are used unchanged for every variant.",
                   "yaw = rotation about camera y (image vertical axis) -> horizontal image motion; rate per frame = mean camera-frame gyro over "
                   "the readout window (c25 convention); yaw_rate_diff = yaw_i - yaw_j (rad/s).",
                   "frame selection per the worker brief (top-120 / bottom-120 of c25 shift_px among trained keyframes, every k-th) rather than "
                   "the gate's wording 'spread over the 3 open rotation / fast chunks' neighbourhoods'.",
                   "resource note: 2 photos + 1 depth decoded per pair (60 pairs -> ~120 photo decodes + 60 depth files, one pair in memory at a time); "
                   "exceeds the brief's '~60 images decoded' because the pre-registered 60 pairs need i and j."],
               pairs=pairs)
    res["runtime_s"] = round(time.time() - t0, 1)
    (OUTD / "stageA.json").write_text(json.dumps(res, indent=1))
    print(f"\n{'set':5s} {'var':5s} {'med tb_x':>9s} {'med tb_y':>9s} {'med |off|':>9s} {'n_tb':>5s} {'n_any':>5s}")
    for setname in ("fast", "slow"):
        for vn in VARIANTS:
            q = summ[setname][vn]; f = lambda x: f"{x:9.3f}" if x is not None else "     None"
            print(f"{setname:5s} {vn:5s} {f(q['med_tb_x'])} {f(q['med_tb_y'])} {f(q['med_all_abs'])} {q['n_pairs_tb']:5d} {q['n_pairs_any']:5d}")
    print("ratios fast vs U:", json.dumps({k: {kk: (round(vv, 3) if vv is not None else None) for kk, vv in v.items()} for k, v in ratios.items()}))
    print("signature:", json.dumps(sig))
    print(f"runtime {res['runtime_s']} s; wrote {OUTD / 'stageA.json'}")


if __name__ == "__main__":
    cmd = sys.argv[1] if len(sys.argv) > 1 else "selftest"
    if cmd == "selftest": print(json.dumps(selftest(), indent=1))
    elif cmd == "stagea": stagea()

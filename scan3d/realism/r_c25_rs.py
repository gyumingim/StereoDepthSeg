"""realism c25: rolling-shutter zero-minute test (CPU only, metadata only). Spec: runs/realism_20261129/c25/GATE.md.
Per keyframe: angular rate (gyro over the frame readout window; also BA-pose finite differences) -> image shift between
first and last row = rate x skew x f (pitch / yaw) or rate x skew x half-diagonal (roll) at the 960x540 training size."""
import csv, gzip, json, time
from pathlib import Path
import numpy as np

ROOT = Path.home() / "scanner/StereoDepthSeg-gsmap/scan3d"
REC = Path.home() / "scanner/StereoDepthSeg/scan3d/recordings/hs_20261112_121801_std60"
DUMP = ROOT / "runs/gsmap_20261125_121801_v2/ba_partners2/run/dump_ba"
POSES = ROOT / "runs/gsmap_20261125_121801_v2/ba_partners2/ba/poses_ba.jsonl.gz"
R = ROOT / "runs/realism_20261129"
CHUNKS = R / "ruler_v2/chunks.json"
OUT = R / "c25/rs.json"
SKEW_ASSUMED_S = 6.54e-3


def so3_log(Rm):
    c = np.clip((np.trace(Rm) - 1) / 2, -1, 1); th = np.arccos(c)
    w = np.array([Rm[2, 1] - Rm[1, 2], Rm[0, 2] - Rm[2, 0], Rm[1, 0] - Rm[0, 1]])
    return w * (0.5 if th < 1e-8 else th / (2 * np.sin(th)))


def stats(v, thr=1.0):
    v = np.asarray(v, float); v = v[np.isfinite(v)]
    if not len(v): return dict(n=0)
    return dict(n=int(len(v)), share_gt_1px=float(np.mean(v > thr)), median=float(np.median(v)),
                p90=float(np.percentile(v, 90)), max=float(v.max()), mean=float(v.mean()))


def main():
    # ---- frames: skew field + timestamps
    fr = list(csv.DictReader(open(REC / "frames_cam5.csv")))
    fidx = np.array([int(r["frame_idx"]) for r in fr]); tmid = np.array([int(r["t_mid_ns"]) for r in fr], np.int64)
    tphys = np.array([int(r["physical_ts_ns"]) for r in fr], np.int64); expo = np.array([int(r["exposure_ns"]) for r in fr])
    skew_ns = np.array([float(r["rolling_shutter_skew_ns"]) if r["rolling_shutter_skew_ns"] not in ("", "null") else np.nan for r in fr])
    res_skew = np.array([float(r["rolling_shutter_skew_ns"]) for r in csv.DictReader(open(REC / "results_cam5.csv"))
                         if r["rolling_shutter_skew_ns"] not in ("", "null")])
    skew_found = bool(np.isfinite(skew_ns).all())
    skew_s = np.where(np.isfinite(skew_ns), skew_ns * 1e-9, SKEW_ASSUMED_S)
    # t_mid relation: t_mid - physical_ts (sensor ts = start of exposure of first row) vs exposure/2 + skew/2
    off = (tmid - tphys) - (expo / 2 + skew_ns / 2)
    t_of = dict(zip(fidx.tolist(), tmid.tolist())); skew_of = dict(zip(fidx.tolist(), skew_s.tolist()))

    # ---- dump (training size intrinsics, keyframes)
    cams = np.load(DUMP / "cams.npz", allow_pickle=True)
    kf = cams["kf"].astype(int); Kr = cams["Kr"].astype(float); W, H = [int(v) for v in cams["size"]]
    fx, fy = Kr[0, 0], Kr[1, 1]; hdiag = 0.5 * np.hypot(W, H)
    with open(DUMP / "img" / f"{kf[0]:05d}.png", "rb") as f: hdr = f.read(24)
    png_w, png_h = int.from_bytes(hdr[16:20], "big"), int.from_bytes(hdr[20:24], "big")
    kf_tdiff_ms = (cams["t_ns"].astype(np.int64) - np.array([t_of[k] for k in kf])) / 1e6

    # ---- gyro (Android type 4 = TYPE_GYROSCOPE, device frame, rad/s)
    gt, gw = [], []
    with open(REC / "imu.csv") as f:
        rd = csv.reader(f); next(rd)
        for r in rd:
            if r[0] == "4": gt.append(int(r[1])); gw.append([float(r[2]), float(r[3]), float(r[4])])
    gt = np.array(gt, np.int64); gw = np.array(gw); o = np.argsort(gt); gt, gw = gt[o], gw[o]
    gtf = (gt - gt[0]).astype(float); g_hz = 1e9 / np.median(np.diff(gt))

    def gyro_window(fi):   # mean omega vector (device frame) over the readout window [t_mid - skew/2, t_mid + skew/2]
        t0 = t_of[fi] - gt[0]; s = skew_of[fi] * 1e9
        ts = np.linspace(t0 - s / 2, t0 + s / 2, 17)
        return np.array([np.interp(ts, gtf, gw[:, j]) for j in range(3)]).mean(1)

    # ---- BA poses (T_world_cam0, cam-to-world; camera axes x right, y down, z forward assumed = image axes)
    P = [json.loads(l) for l in gzip.open(POSES, "rt")]
    P = [p for p in P if p.get("type") == "pose"]
    pf = np.array([p["frame"] for p in P]); pt = np.array([p["t_ns"] for p in P], np.int64)
    pR = np.array([np.array(p["T_world_cam0"]).reshape(4, 4)[:3, :3] for p in P]); o = np.argsort(pf); pf, pt, pR = pf[o], pt[o], pR[o]
    pose_pos = {f: i for i, f in enumerate(pf.tolist())}

    def pose_rate(fi):   # camera-frame omega from neighbouring pose frames (central difference), rad/s
        i = pose_pos.get(fi)
        if i is None: return None
        a, b = max(i - 1, 0), min(i + 1, len(pf) - 1)
        if a == b: return None
        dt = (pt[b] - pt[a]) * 1e-9
        return so3_log(pR[a].T @ pR[b]) / dt, int(pf[b] - pf[a])

    # ---- device -> camera rotation from gyro vs pose rates (orthogonal Procrustes on pose frames with short spans)
    A, B = [], []
    for f in pf.tolist():
        pr = pose_rate(f)
        if pr is None or pr[1] > 8: continue
        A.append(gyro_window(f)); B.append(pr[0])
    A, B = np.array(A), np.array(B)
    U, S, Vt = np.linalg.svd(B.T @ A); Rcd = U @ np.diag([1, 1, np.linalg.det(U @ Vt)]) @ Vt   # cam = Rcd @ dev
    gc = A @ Rcd.T
    corr_axes = [float(np.corrcoef(gc[:, j], B[:, j])[0, 1]) for j in range(3)]
    corr_norm = float(np.corrcoef(np.linalg.norm(gc, axis=1), np.linalg.norm(B, axis=1))[0, 1])
    resid_dps = float(np.degrees(np.median(np.linalg.norm(gc - B, axis=1))))
    Rcd_round = np.round(Rcd).astype(int)

    def shifts(w_cam, sk):
        sx = abs(w_cam[0]) * sk * fy      # pitch (about image x = row direction): vertical image motion
        sy = abs(w_cam[1]) * sk * fx      # yaw (about image y): horizontal image motion
        sz = abs(w_cam[2]) * sk * hdiag   # roll about optical axis, at the image corner
        return dict(pitch_px=float(sx), yaw_px=float(sy), roll_px=float(sz), shift_px=float(max(sx, sy, sz)))

    def rec_for(fi):
        sk = skew_of[fi]; out = dict(frame=int(fi), skew_ms=sk * 1e3)
        wd = gyro_window(fi); wc = Rcd @ wd
        out["gyro_rate_dps"] = float(np.degrees(np.linalg.norm(wc)))
        out["gyro_cam_dps"] = [float(x) for x in np.degrees(wc)]
        out["gyro"] = shifts(wc, sk)
        pr = pose_rate(fi)
        if pr is not None:
            out["pose_rate_dps"] = float(np.degrees(np.linalg.norm(pr[0]))); out["pose_cam_dps"] = [float(x) for x in np.degrees(pr[0])]
            out["pose_span_frames"] = pr[1]; out["pose"] = shifts(pr[0], sk)
        return out

    kfr = [rec_for(int(k)) for k in kf]
    g_sh = np.array([r["gyro"]["shift_px"] for r in kfr])
    p_sh = np.array([r["pose"]["shift_px"] if "pose" in r else np.nan for r in kfr])
    m = np.isfinite(p_sh)
    kf_corr = float(np.corrcoef(g_sh[m], p_sh[m])[0, 1])
    kf_rate_corr = float(np.corrcoef([kfr[i]["gyro_rate_dps"] for i in np.where(m)[0]], [kfr[i]["pose_rate_dps"] for i in np.where(m)[0]])[0, 1])

    comp = {c: stats([r["gyro"][c] for r in kfr]) for c in ("pitch_px", "yaw_px", "roll_px")}
    ch = json.load(open(CHUNKS)); chunk_out = []; kfs = set(kf.tolist())
    for c in ch["chunks"]:
        frs = [f for f in range(c["lo"], c["hi"] + 1) if f in t_of]
        rr = [rec_for(f) for f in frs]
        chunk_out.append(dict(centre=c["centre"], lo=c["lo"], hi=c["hi"], kind=c["kind"], box=c["box"],
                              gyro_all_frames=stats([r["gyro"]["shift_px"] for r in rr]),
                              pose_frames=stats([r["pose"]["shift_px"] for r in rr if "pose" in r]),
                              gyro_keyframes_in_chunk=stats([r["gyro"]["shift_px"] for r in rr if r["frame"] in kfs]),
                              gyro_rate_dps_median=float(np.median([r["gyro_rate_dps"] for r in rr]))))
    held = set(ch["held_kf"])
    crop_rows = 4080 * 9 / 16   # sensor rows covered by a 16:9 centre crop of the 4080x3060 array (2295)
    res = dict(
        made=time.strftime("%Y-%m-%d %H:%M:%S"), script="realism/r_c25_rs.py", gate="runs/realism_20261129/c25/GATE.md",
        inputs=dict(frames=str(REC / "frames_cam5.csv"), results=str(REC / "results_cam5.csv"), imu=str(REC / "imu.csv"),
                    meta=str(REC / "meta.json"), cams=str(DUMP / "cams.npz"), poses=str(POSES), chunks=str(CHUNKS)),
        skew=dict(field="rolling_shutter_skew_ns (frames_cam5.csv and results_cam5.csv)", found=skew_found,
                  frames_ms=dict(min=float(np.nanmin(skew_ns)) / 1e6, median=float(np.nanmedian(skew_ns)) / 1e6, max=float(np.nanmax(skew_ns)) / 1e6, n=int(len(skew_ns))),
                  results_ms=dict(min=float(res_skew.min()) / 1e6, median=float(np.median(res_skew)) / 1e6, max=float(res_skew.max()) / 1e6, n=int(len(res_skew))),
                  t_mid_minus_physical_minus_halfexp_halfskew_ns=dict(median=float(np.median(off)), maxabs=float(np.abs(off).max()))),
        orientation=dict(train_size=[W, H], png_header_size=[png_w, png_h], stream="1920x1080 from pixel array 4080x3060",
                         Kr_fx_fy_cx_cy=[fx, fy, Kr[0, 2], Kr[1, 2]],
                         rows_run_along="image x (width, 960)", readout_along="image height (540 rows)",
                         evidence="dump decoded 960x540 (=1920x1080/2, landscape like the 4080x3060 array); Kr cx,cy ~ W/2,H/2; "
                                  "results lens_intrinsics cx 2047.7 of 4080 -> 481.8 px at 960 matches Kr cx 482.6 (no 90 deg rotation); dump.log has no rotation step",
                         gyro_device_to_cam_R=Rcd.tolist(), gyro_device_to_cam_R_rounded=Rcd_round.tolist(), half_diagonal_px=float(hdiag)),
        gyro=dict(available=True, type="imu.csv type 4 (Android TYPE_GYROSCOPE, rad/s, device frame)", n=int(len(gt)), rate_hz=float(g_hz),
                  window="mean omega vector over [t_mid - skew/2, t_mid + skew/2] (17 linear-interp samples), then abs per camera axis",
                  vs_pose=dict(n_frames=int(len(A)), corr_per_cam_axis=corr_axes, corr_rate_norm=corr_norm, median_residual_dps=resid_dps,
                               kf_shift_corr=kf_corr, kf_rate_corr=kf_rate_corr)),
        keyframes=dict(n=int(len(kf)), gyro=stats(g_sh), pose=stats(p_sh), gyro_components=comp,
                       gyro_held_kf=stats([r["gyro"]["shift_px"] for r in kfr if r["frame"] in held]),
                       gyro_if_skew_scaled_to_crop=stats(g_sh * crop_rows / 3060),
                       kf_t_ns_minus_frames_t_mid_ms=dict(median=float(np.median(kf_tdiff_ms)), maxabs=float(np.abs(kf_tdiff_ms).max()))),
        chunks=chunk_out,
        assumptions=[
            "skew = recorded rolling_shutter_skew_ns per frame taken as the first-to-last-row readout time of the 1080-row output image (gate's stated assumption). "
            "If it is instead the full 3060-row array and the 16:9 output is a centre crop (2295 rows), the visible skew is 0.75x: keyframes.gyro_if_skew_scaled_to_crop (not gating).",
            "readout window centred on t_mid_ns (meta timestamp_ref = mid_exposure; t_mid - physical_ts = exposure/2 + skew/2, see skew.t_mid_minus...).",
            "gyro and frame timestamps on the same elapsed-ns clock; no gyro-camera time offset estimated/applied.",
            "device->camera axis mapping estimated by orthogonal Procrustes between gyro and BA-pose rates (not from a calibration file).",
            "BA poses T_world_cam0 are camera-to-world with OpenCV camera axes (x right, y down, z forward) = training image axes; pose rate = central difference over neighbouring BA pose frames (pose_span_frames).",
            "f = training Kr (fx, fy at 960x540); small-angle; pitch/yaw shift uses f (image-centre approximation); roll uses half-diagonal; OIS off (ois_mode 0), EIS off; lens distortion ignored.",
            "shift_px = max(pitch, yaw, roll) per frame, not their vector sum.",
            "chunk stats: all frames lo..hi with gyro (every frame); pose stats over frames in that range that have a BA pose."]
    )
    res["keyframes"]["per_kf"] = kfr
    OUT.parent.mkdir(parents=True, exist_ok=True); json.dump(res, open(OUT, "w"), indent=1)
    # ---- compact table
    print(f"skew field rolling_shutter_skew_ns: frames {res['skew']['frames_ms']}  results {res['skew']['results_ms']}")
    print(f"gyro type4 n={len(gt)} {g_hz:.0f} Hz; dev->cam R rounded {Rcd_round.tolist()}; corr axes {np.round(corr_axes, 3)} "
          f"norm {corr_norm:.3f} resid {resid_dps:.2f} dps (n={len(A)}); kf shift corr gyro/pose {kf_corr:.3f} rate corr {kf_rate_corr:.3f}")
    print(f"t_mid offset check median {np.median(off):.0f} ns maxabs {np.abs(off).max():.0f}; kf t_ns - t_mid median {np.median(kf_tdiff_ms):.3f} ms maxabs {np.abs(kf_tdiff_ms).max():.3f}")
    def row(name, s): print(f"{name:36s} n={s.get('n', 0):4d} >1px={100 * s.get('share_gt_1px', np.nan):5.1f}%  med={s.get('median', np.nan):.3f} p90={s.get('p90', np.nan):.3f} max={s.get('max', np.nan):.3f}")
    row("KF gyro shift_px", res["keyframes"]["gyro"]); row("KF pose shift_px", res["keyframes"]["pose"])
    for k, s in comp.items(): row(f"KF gyro {k}", s)
    row("KF gyro held_kf", res["keyframes"]["gyro_held_kf"]); row("KF gyro skew x0.75 (crop alt)", res["keyframes"]["gyro_if_skew_scaled_to_crop"])
    for c in chunk_out:
        row(f"chunk {c['centre']} {c['kind'][:5]} {c['box']} gyro all", c["gyro_all_frames"])
        row(f"   pose frames", c["pose_frames"]); row(f"   gyro kf in chunk", c["gyro_keyframes_in_chunk"])
    print("wrote", OUT)


if __name__ == "__main__":
    main()

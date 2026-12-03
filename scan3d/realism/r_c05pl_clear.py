#!/usr/bin/env python3
"""c05pl before/after made clearly visible (2026-12-03, CPU only, read-only on run data).
before = c05b3r fused (inputs/fused_moge3br_vitg), after = c05pl fused (inputs/fused_pl), planes = c05pl/planes_full.json.
replaced px = (F == 2) & (Z_after != Z_before)  (same rule as r_c05pl_extra.py).
Per pixel inside a SAM planar mask: plane = argmin |n.X_after + o| over the planes of the pixel's class group (floor / ceiling / wall+door),
kept only if that |distance| < 15 cm; the SAME plane is used to measure the before point. X = backproject(z-depth, Kr, T cam->world).
Frames: kf 3299 (floor), kf 625 (wall) + the 2 other keyframes with the most replaced px.
Outputs (new files only) -> site/c05pl/clear/: kfXXXXX_{1_dist,2_diff,3_profile,4_side}.png + clear_stats.json
  python r_c05pl_clear.py"""
import json, sys, time
from pathlib import Path
import numpy as np
import cv2
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
from matplotlib import font_manager
sys.path.insert(0, str(Path(__file__).resolve().parent))
import r_c05pl_planes as P  # noqa: E402

OUT = Path("/mnt/c/Users/a3162/scan3d_handoff/site/c05pl/clear")
FONT = Path("/mnt/c/Windows/Fonts/malgun.ttf")
if FONT.exists():
    font_manager.fontManager.addfont(str(FONT)); plt.rcParams["font.family"] = font_manager.FontProperties(fname=str(FONT)).get_name()
plt.rcParams["axes.unicode_minus"] = False
LIM = 2.0  # cm color scale (floor offsets are ~1 cm; +-5 looked washed out)
GRP = {1: "floor", 2: "wall", 3: "ceiling", 4: "wall"}
C_B, C_A = "#e8730c", "#1f6fd1"


def gray_bg(rgb):
    g = cv2.cvtColor(rgb, cv2.COLOR_BGR2GRAY).astype(float) / 255.0
    return np.dstack([0.55 + 0.25 * g] * 3)  # light grey photo


def colorize(v, valid, nodepth, bg, cmap="RdBu_r"):
    cm = plt.get_cmap(cmap); img = bg.copy()
    c = cm(np.clip((v + LIM) / (2 * LIM), 0, 1))[..., :3]
    img[valid] = c[valid]; img[nodepth] = 0
    return img


def plane_dist(Z, K, Tc, planes, pidx):
    H, W = Z.shape; v, u = np.mgrid[0:H, 0:W]
    Pc = np.stack([(u - K[0, 2]) / K[0, 0] * Z, (v - K[1, 2]) / K[1, 1] * Z, Z], -1)
    X = Pc @ Tc[:3, :3].T + Tc[:3, 3]
    N = np.array([p["n"] for p in planes]); O = np.array([p["o"] for p in planes])
    D = X @ N.T + O  # H,W,nplanes
    return X, D


def main():
    t0 = time.time(); OUT.mkdir(parents=True, exist_ok=True)
    kf, T, K, W, H, vm = P.cams(); PLJ = json.loads((P.PL / "planes_full.json").read_text()); planes = PLJ["planes"]
    kinds = np.array([p["kind"] for p in planes]); idx_of = {i: ci for ci, i in enumerate(kf)}
    BEF, AFT = P.C05B3R["full"], P.OUTF["full"]
    # count replaced px per kf
    cnt = []
    for i in kf:
        fb = np.load(BEF / f"{i:05d}.npz"); Za = np.load(AFT / f"{i:05d}.npz")["Z"]
        cnt.append(int(((fb["F"] == 2) & (Za != fb["Z"])).sum()))
    cnt = np.array(cnt); order = [int(kf[j]) for j in np.argsort(-cnt)]
    frames = [3299, 625] + [i for i in order if i not in (3299, 625)][:2]
    stats_all = dict(made=time.strftime("%F %T"), script=__file__, before=str(BEF), after=str(AFT), planes=str(P.PL / "planes_full.json"),
                     rule=__doc__, replaced_px_per_kf_top10={str(int(kf[j])): int(cnt[j]) for j in np.argsort(-cnt)[:10]}, frames={})
    for i in frames:
        ci = idx_of[i]; Tc = T[ci]
        fb = np.load(BEF / f"{i:05d}.npz"); Zb = fb["Z"].astype(np.float64); F = fb["F"]; Za = np.load(AFT / f"{i:05d}.npz")["Z"].astype(np.float64)
        rgb = cv2.imread(str(P.DUMP / "img" / f"{i:05d}.png")); bg = gray_bg(rgb)
        cls, inst, n, _ = P.labels(i, H, W)
        okb = (F > 0) & np.isfinite(Zb) & (Zb > 0); oka = (F > 0) & np.isfinite(Za) & (Za > 0)
        rep = (F == 2) & (Za != Zb) & okb & oka
        Xa, Da = plane_dist(np.where(oka, Za, 0), K, Tc, planes, None); Xb, Db = plane_dist(np.where(okb, Zb, 0), K, Tc, planes, None)
        # candidate planes per class group
        allowed = np.zeros((H, W, len(planes)), bool)
        for c, g in GRP.items():
            allowed[cls == c] = (kinds == g)
        Dm = np.where(allowed, np.abs(Da), np.inf); pid = Dm.argmin(-1); dmin = np.take_along_axis(Dm, pid[..., None], -1)[..., 0]
        hasp = (cls > 0) & oka & okb & (dmin < 0.15)
        da = np.take_along_axis(Da, pid[..., None], -1)[..., 0] * 100; db = np.take_along_axis(Db, pid[..., None], -1)[..., 0] * 100
        rp = rep & hasp
        tag = GRP.get(int(np.bincount(cls[rep]).argmax()) if rep.any() else 0, "?")
        def st(x):
            x = np.abs(x); return (float(np.sqrt(np.mean(x ** 2))), float(np.percentile(x, 90))) if len(x) else (float("nan"),) * 2
        sb_r, sa_r = st(db[rp]), st(da[rp]); sb_m, sa_m = st(db[hasp]), st(da[hasp])
        diff = (Za - Zb) * 100
        s = dict(kind_mostly=tag, replaced_px=int(rep.sum()), replaced_px_with_plane=int(rp.sum()), inmask_px_with_plane=int(hasp.sum()),
                 replaced_rms_p90_cm_before=sb_r, replaced_rms_p90_cm_after=sa_r, inmask_rms_p90_cm_before=sb_m, inmask_rms_p90_cm_after=sa_m,
                 diff_cm_median_abs=float(np.median(np.abs(diff[rep]))) if rep.any() else None,
                 diff_cm_p90_abs=float(np.percentile(np.abs(diff[rep]), 90)) if rep.any() else None,
                 diff_cm_median_signed=float(np.median(diff[rep])) if rep.any() else None,
                 planes_used={str(int(k)): int(v) for k, v in zip(*np.unique(pid[rp], return_counts=True))})
        nod_b = ~okb; nod_a = ~oka
        # ---- 1 distance maps
        fig, ax = plt.subplots(1, 2, figsize=(16, 5.2), dpi=100)
        for a, d, nod, nm, sr, sm in ((ax[0], db, nod_b, "BEFORE (c05b3r)", sb_r, sb_m), (ax[1], da, nod_a, "AFTER (c05pl)", sa_r, sa_m)):
            a.imshow(colorize(d, hasp, nod, bg)); a.set_axis_off()
            cont = cv2.dilate(rep.astype(np.uint8), np.ones((3, 3), np.uint8)) - rep.astype(np.uint8)
            yy, xx = np.nonzero(cont); a.scatter(xx, yy, s=0.05, c="k", alpha=0.35)
            a.set_title(f"{nm}  plane distance (cm)", fontsize=13)
            a.text(8, 22, f"replaced px: RMS {sr[0]:.2f} cm, p90 |d| {sr[1]:.2f} cm\nall planar px: RMS {sm[0]:.2f} cm, p90 {sm[1]:.2f} cm",
                   fontsize=11, color="k", va="top", bbox=dict(fc="white", ec="none", alpha=0.85))
        sm_ = plt.cm.ScalarMappable(cmap="RdBu_r", norm=plt.Normalize(-LIM, LIM))
        cb = fig.colorbar(sm_, ax=ax, fraction=0.025, pad=0.01); cb.set_label("distance from fitted plane (cm, clipped +-2)")
        fig.suptitle(f"kf {i} ({tag})  grey = not planar mask / no plane within 15 cm, black = no depth, dotted = replaced area edge", fontsize=11)
        fig.savefig(OUT / f"kf{i:05d}_1_dist.png", bbox_inches="tight"); plt.close(fig)
        # ---- 2 diff map
        fig, ax = plt.subplots(1, 2, figsize=(16, 5.2), dpi=100, gridspec_kw=dict(width_ratios=[1, 1]))
        ax[0].imshow(rgb[..., ::-1]); ax[0].set_axis_off(); ax[0].set_title("photo", fontsize=13)
        ax[1].imshow(colorize(diff, rep, nod_a & nod_b, bg)); ax[1].set_axis_off()
        ax[1].set_title("AFTER - BEFORE depth (cm), replaced px only  (+ = farther)", fontsize=13)
        if rep.any():
            ax[1].text(8, 22, f"replaced {int(rep.sum())} px ({rep.mean() * 100:.1f} %)\n|change| median {s['diff_cm_median_abs']:.2f} cm, p90 {s['diff_cm_p90_abs']:.2f} cm",
                       fontsize=11, va="top", bbox=dict(fc="white", ec="none", alpha=0.85))
        cb = fig.colorbar(sm_, ax=ax, fraction=0.025, pad=0.01); cb.set_label("cm (clipped +-2)")
        fig.savefig(OUT / f"kf{i:05d}_2_diff.png", bbox_inches="tight"); plt.close(fig)
        # ---- 3 profile (row and column with most replaced+plane px)
        r = int(rp.sum(1).argmax()); c = int(rp.sum(0).argmax())
        fig = plt.figure(figsize=(16, 9), dpi=100); gs = fig.add_gridspec(2, 2, width_ratios=[1, 2.2])
        a0 = fig.add_subplot(gs[:, 0]); a0.imshow(rgb[..., ::-1]); a0.axhline(r, color="m", lw=1.5); a0.axvline(c, color="c", lw=1.5); a0.set_axis_off()
        ov = np.zeros((H, W, 4)); ov[rep] = (1, 1, 0, 0.35); a0.imshow(ov); a0.set_title("magenta = row, cyan = column, yellow = replaced", fontsize=10)
        for k, (lab, line_m, xs, db_l, da_l, rp_l) in enumerate((("row %d (x = pixel column)" % r, "m", np.arange(W), db[r], da[r], rp[r] if True else None),
                                                                  ("column %d (x = pixel row)" % c, "c", np.arange(H), db[:, c], da[:, c], rp[:, c]))):
            a = fig.add_subplot(gs[k, 1]); hp = hasp[r] if k == 0 else hasp[:, c]
            yb = np.where(hp, db_l, np.nan); ya = np.where(hp, da_l, np.nan)
            a.plot(xs, yb, color=C_B, lw=2.2, label="before (c05b3r)"); a.plot(xs, ya, color=C_A, lw=2.2, label="after (c05pl)")
            a.fill_between(xs, -100, 100, where=rp_l, color="#f2d14b", alpha=0.25, step="mid", label="replaced px")
            a.axhline(0, color="k", lw=0.8, ls="--")
            v = np.concatenate([yb[np.isfinite(yb)], ya[np.isfinite(ya)]]); m = max(2.0, np.percentile(np.abs(v), 99) * 1.2) if len(v) else 5
            a.set_ylim(-m, m); a.set_xlim(xs[0], xs[-1]); a.set_ylabel("distance from plane (cm)"); a.set_title(lab, fontsize=11, color=line_m if line_m != "c" else "teal")
            a.grid(alpha=0.3); a.legend(loc="upper right", fontsize=9)
            rr = rp_l
            if rr.any():
                a.text(0.01, 0.04, f"on replaced px: before RMS {np.sqrt(np.nanmean(yb[rr] ** 2)):.2f} cm, after RMS {np.sqrt(np.nanmean(ya[rr] ** 2)):.2f} cm",
                       transform=a.transAxes, fontsize=10, bbox=dict(fc="white", ec="none", alpha=0.85))
        fig.suptitle(f"kf {i} ({tag}) cross-sections: distance from fitted plane", fontsize=13); fig.tight_layout()
        fig.savefig(OUT / f"kf{i:05d}_3_profile.png"); plt.close(fig)
        s["profile_row"], s["profile_col"] = r, c
        # ---- 4 side view along the dominant plane of the replaced region
        if rp.any():
            pd = int(np.bincount(pid[rp]).argmax()); pl = planes[pd]; nvec = np.array(pl["n"]); o = pl["o"]
            sel = rp & (pid == pd); Pa = Xa[sel]; Pb = Xb[sel]
            Q = Pa - np.outer(Pa @ nvec + o, nvec); Q0 = Q - Q.mean(0)
            _, _, vt = np.linalg.svd(Q0[:: max(1, len(Q0) // 20000)], full_matrices=False); ax1 = vt[0] - (vt[0] @ nvec) * nvec; ax1 /= np.linalg.norm(ax1)
            ca = Q0 @ ax1; cb_ = (Pb - Pb.mean(0) * 0 - Q.mean(0)) @ ax1
            ha, hb = Pa @ nvec + o, Pb @ nvec + o; EX = 5.0
            sub = np.random.default_rng(0).permutation(len(ca))[:40000]
            fig, ax = plt.subplots(3, 1, figsize=(16, 8.5), dpi=100, sharex=True, gridspec_kw=dict(height_ratios=[1, 1, 1.4]))
            yl = max(0.05, float(np.percentile(np.abs(hb), 99.5)) * EX * 1.3)
            for a, x, h, col, nm, sz in ((ax[0], cb_, hb, C_B, "BEFORE (c05b3r)", 0.8), (ax[1], ca, ha, C_A, "AFTER (c05pl)", 2.0)):
                a.scatter(x[sub], h[sub] * EX, s=sz, c=col, alpha=0.6, lw=0)
                a.axhline(0, color="k", lw=0.6, ls="--"); a.grid(alpha=0.3); a.set_ylim(-yl, yl)
                sd = float(np.std(h) * 100); p = np.percentile(h * 100, [5, 95])
                a.set_title(f"{nm}  x{EX:.0f}: thickness 5-95 % = {p[1] - p[0]:.2f} cm, std {sd:.2f} cm", fontsize=12)
                a.set_ylabel(f"off-plane x{EX:.0f} (m)")
            EX2 = 50.0; a = ax[2]
            a.scatter(cb_[sub], hb[sub] * EX2, s=0.8, c=C_B, alpha=0.5, lw=0, label="before")
            a.scatter(ca[sub], ha[sub] * EX2, s=2.0, c=C_A, alpha=0.8, lw=0, label="after")
            a.grid(alpha=0.3); a.legend(loc="upper right", markerscale=8, fontsize=10)
            a.set_ylabel(f"off-plane x{EX2:.0f} (m)"); a.set_title(f"overlay, VERTICAL x{EX2:.0f} (1 cm real = 0.5 m on this axis)", fontsize=12)
            ax[2].set_xlabel("along the plane (m)")
            fig.suptitle(f"kf {i}: side view of replaced px on plane {pd} ({pl['kind']}), looking along the plane - VERTICAL EXAGGERATED (x{EX:.0f} top two, x{EX2:.0f} bottom)", fontsize=13)
            fig.tight_layout(); fig.savefig(OUT / f"kf{i:05d}_4_side.png"); plt.close(fig)
            s["side_plane"] = pd; s["side_thickness_5_95_cm"] = dict(before=float(np.ptp(np.percentile(hb * 100, [5, 95]))), after=float(np.ptp(np.percentile(ha * 100, [5, 95]))))
        stats_all["frames"][str(i)] = s; print(i, json.dumps(s), flush=True)
    stats_all["runtime_s"] = round(time.time() - t0, 1)
    (OUT / "clear_stats.json").write_text(json.dumps(stats_all, indent=1)); print("DONE", stats_all["runtime_s"])


if __name__ == "__main__":
    main()

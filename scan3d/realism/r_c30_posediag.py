#!/usr/bin/env python3
"""realism c30: pose-residual diagnosis (B07 step 0). Spec (fixed before this script): runs/realism_20261129/c30/GATE.md.

Scene frozen (no gradient on any Gaussian, nothing written into any map). Per test photo a 6-DoF camera correction
xi = (omega rotation vector [rad], rho [m]) in se(3), LEFT-multiplied in the camera frame:
    viewmat(xi) = exp(xi) @ inv(T_c2w)          (T_c2w = BA pose, cam -> world; viewmat = world -> cam)
start xi = 0, Adam 150 steps (lr rotation LR_ROT, translation LR_TRANS), loss = gsm_train photo loss 0.8 L1 + 0.2 D-SSIM with the
invalid border replaced by the photo (exactly as gsm_train; exposure / ISP-per-image NOT applied). The best-loss iterate of the
151 evaluated iterates (xi_0 .. xi_150) is kept. Renders = the ruler call (r_v2.Map / r_heldout.render_fn: 2DGS / 3DGS, "RGB",
near 0.02, far 20, SH deg of the map, ISP.apply(rgb, None) if the map has one, clamp 0..1).
Scores BEFORE / AFTER with the ruler's own metrics: LPIPS(alex) on the border-filled image, PSNR on valid px; G2 also psnr_al
(per-channel affine colour fit, r_v2.g2 rule). Sets:
  G1 = base_s0 on the 161 r_heldout partner frames (ba2 poses);  G2 = twin_s0, twin_s1 on the 30 open-chunk test frames (r_v2 g2).
Readings per frame: rot_deg = |omega|, trans_mm = |camera-centre shift|, shift_px = mean image displacement of a 5x5 grid
(u at 10..90 % of W, v at 10..90 % of H) back-projected at the frame's median rendered depth (2DGS expected depth at the BA pose,
pixels valid & alpha > 0.5) and re-projected with the corrected camera; d_lpips, d_psnr (, d_psnr_al) = after - before.
Controls on base_s0 (run first): K1 = 10 evenly spaced G1 frames, start pose yawed +0.10 deg about the camera y axis, optimised;
pose diff to the unperturbed-optimised pose (deg, median < 0.03) and |PSNR diff| (median < 0.05 dB). K2 = same 10 frames, target =
the map's own render at the BA pose, optimised from 0: median shift_px < 0.1. A failed control -> void = true, open_b07 = null.

AMENDMENT (GATE.md 2026-12-01 00:42:05, replaces the old decision rule; implemented before the first run):
 Checkerboard tiles of TILE = 32 px over the image (tile (tx, ty) = (u // 32, v // 32); "black" iff (tx + ty) even), intersected with
 the valid mask. FIT on black-tile valid px only: L1 = mean |x - g| over black-valid px (and channels); D-SSIM = 1 - mean over
 black-valid px of the SSIM map (gsm_train.ssim formula, map not mean), where the SSIM input is the render with every pixel that is
 NOT black-valid replaced by the photo (so white-tile / border pixels give exactly zero gradient even inside the 11 px SSIM window -
 the clean equivalent of "SSIM map on the full image averaged over black px", which would leak up to 5 px of white-tile pixels into
 the fit). SCORE: psnr_w / l1_w on white-tile valid px only, before / after; full-image LPIPS / PSNR kept as readings, and the G2
 BEFORE full-image LPIPS assertion vs the stored ruler json is unchanged.
 K2b (null floor) = on the 10 K1 control frames: diff = [white dPSNR of the plain fit] - [white dPSNR of the K1-perturbed fit], both
 dPSNR measured against the SAME before score (plain BA pose), i.e. diff = psnr_w(after plain) - psnr_w(after K1); null_spread_db =
 sample SD (ddof 1) of diff over the 10 frames; max |diff| also stored.
 DECISION on G1 (base_s0) only: open_b07 iff median shift_px >= 0.5 AND mean d_psnr_w >= 0.20 dB AND mean d_psnr_w > 3 x null_spread_db;
 if 0.4 <= median shift_px <= 0.7 -> unclear = true and open_b07 = false (repeat with 300 steps before any decision).
 G2 (twin_s0, twin_s1) reading only: g2_ruler_note = mean d_psnr_w >= 0.3 dB in BOTH twins. K1 or K2 failed -> void, open_b07 = null.
  python r_c30_posediag.py [twin_s0=PT] [twin_s1=PT] [base_s0=PT] [out=DIR]
"""
import json, math, os, sys, time
from pathlib import Path

import numpy as np

HERE = Path(__file__).resolve().parent
ROOT = HERE.parent
sys.path.insert(0, str(HERE)); sys.path.insert(0, str(ROOT / "appear")); sys.path.insert(0, str(ROOT / "gsmap"))

# ---------------------------------------------------------------- constants (gate c30)
STEPS = 150
LR_ROT = 2e-4          # rad
LR_TRANS = 2e-4        # m
W_L1, W_DSSIM = 0.8, 0.2
K1_YAW_DEG = 0.10
K1_POSE_TOL_DEG = 0.03     # median
K1_SCORE_TOL_DB = 0.05     # median |PSNR(K1 recovered) - PSNR(unperturbed optimised)|
K2_SHIFT_TOL_PX = 0.10     # median
N_CTRL = 10
DEC_SHIFT_PX = 0.5         # G1 median pixel shift (amendment)
DEC_GAIN_DB = 0.20         # G1 mean white-tile PSNR gain (amendment)
NULL_MULT = 3.0            # gain must be > NULL_MULT x K2b null_spread_db
UNCLEAR_LO, UNCLEAR_HI = 0.4, 0.7   # G1 median shift in [lo, hi] -> unclear, no B07
G2_NOTE_DB = 0.3           # G2 white-tile gain in both twins -> ruler note (reading only)
TILE = 32                  # checkerboard tile (px)
STORED_TOL = 1e-3          # BEFORE G2 open-mean LPIPS vs stored ruler json
GRID = 5

R = ROOT / "runs/realism_20261129"
DEFAULTS = dict(
    twin_s0=str(R / "twin0/gs/gaussians.pt"),
    twin_s1=str(R / "twin1/gs/gaussians.pt"),
    base_s0=str(ROOT / "runs/gsmap_20261125_121801_v2/ffsonly_ba2/b/gs/gaussians.pt"),   # G0 in realism/run_c.sh
    out=str(R / "c30"),
)
STORED_G2 = dict(twin_s0=R / "v2/base/twin_s0_g2.json", twin_s1=R / "v2/base/twin_s1_g2.json")
STORED_G1 = R / "c05/heldout.json"      # r_heldout table with base_s0 (record only)
RS_JSON = R / "c25/rs.json"             # gyro per chunk (record only)


def now():
    return time.strftime("%F %T")


def log(*a):
    print(now(), *a, flush=True)


def die(msg):
    print(f"{now()} FATAL: {msg}", file=sys.stderr, flush=True)
    sys.exit(1)


def wjson_atomic(p, d):
    p = Path(p); tmp = p.with_name(p.name + ".tmp")
    tmp.write_text(json.dumps(d, indent=1)); os.replace(tmp, p)


def wtext_atomic(p, s):
    p = Path(p); tmp = p.with_name(p.name + ".tmp")
    tmp.write_text(s); os.replace(tmp, p)


# ---------------------------------------------------------------- se(3) (torch, differentiable, safe at 0)
def hat(w):
    import torch
    z = torch.zeros((), dtype=w.dtype, device=w.device)
    return torch.stack([torch.stack([z, -w[2], w[1]]), torch.stack([w[2], z, -w[0]]), torch.stack([-w[1], w[0], z])])


def se3_exp(xi):
    """xi = (omega[3] rad, rho[3] m) -> 4x4 SE(3) = [[R, V rho], [0, 1]] (right-handed, Rodrigues; Taylor near 0)."""
    import torch
    w, rho = xi[:3], xi[3:]
    th2 = (w * w).sum(); small = th2 < 1e-8
    th = torch.sqrt(torch.where(small, torch.ones_like(th2), th2))
    A = torch.where(small, 1 - th2 / 6, torch.sin(th) / th)
    B = torch.where(small, 0.5 - th2 / 24, (1 - torch.cos(th)) / torch.where(small, torch.ones_like(th2), th2))
    C = torch.where(small, 1.0 / 6 - th2 / 120, (th - torch.sin(th)) / torch.where(small, torch.ones_like(th2), th2 * th))
    Wm = hat(w); I = torch.eye(3, dtype=xi.dtype, device=xi.device); W2 = Wm @ Wm
    Rm = I + A * Wm + B * W2; V = I + B * Wm + C * W2
    top = torch.cat([Rm, (V @ rho)[:, None]], 1)
    bot = torch.tensor([[0.0, 0.0, 0.0, 1.0]], dtype=xi.dtype, device=xi.device)
    return torch.cat([top, bot], 0)


def rot_angle_deg(Rm):
    return float(np.degrees(np.arccos(np.clip((np.trace(Rm) - 1) / 2, -1, 1))))


def grid_points(W, H):
    u = np.linspace(0.1 * W, 0.9 * W, GRID); v = np.linspace(0.1 * H, 0.9 * H, GRID)
    uu, vv = np.meshgrid(u, v); return np.stack([uu.ravel(), vv.ravel()], 1)


def pixel_shift(E, K, depth, W, H):
    """mean |u' - u| (px) of the 5x5 grid back-projected at `depth` in the BA camera, moved by camera-frame transform E (4x4)."""
    uv = grid_points(W, H); Ki = np.linalg.inv(K)
    X = (np.c_[uv, np.ones(len(uv))] @ Ki.T) * depth
    Xn = X @ E[:3, :3].T + E[:3, 3]
    p = Xn @ K.T; p = p[:, :2] / p[:, 2:3]
    return float(np.linalg.norm(p - uv, axis=1).mean())


def tile_masks(vm, tile=TILE):
    """checkerboard split of the valid mask vm (H x W bool): (black, white) bool arrays, black iff (u//tile + v//tile) even."""
    H, W = vm.shape
    v, u = np.mgrid[0:H, 0:W]
    blk = ((u // tile + v // tile) % 2) == 0
    return vm & blk, vm & ~blk


def ssim_map(x, y, C1=0.01 ** 2, C2=0.03 ** 2):
    """gsm_train.ssim with the same window / constants, returning the per-pixel map (1, C, H, W) instead of its mean."""
    import torch
    import torch.nn.functional as Fn
    g = torch.exp(-((torch.arange(11, device=x.device) - 5.0) ** 2) / (2 * 1.5 ** 2)); g = g / g.sum()
    w = (g[:, None] * g[None, :])[None, None].repeat(x.shape[1], 1, 1, 1)
    conv = lambda t: Fn.conv2d(t, w, padding=5, groups=x.shape[1])  # noqa: E731
    mx, my = conv(x), conv(y)
    sxx, syy, sxy = conv(x * x) - mx * mx, conv(y * y) - my * my, conv(x * y) - mx * my
    return ((2 * mx * my + C1) * (2 * sxy + C2)) / ((mx * mx + my * my + C1) * (sxx + syy + C2))


def pose_readings(E, K, depth, W, H):
    return dict(rot_deg=rot_angle_deg(E[:3, :3]), trans_mm=float(np.linalg.norm(E[:3, 3]) * 1000), shift_px=pixel_shift(E, K, depth, W, H))


# ---------------------------------------------------------------- GPU part
class Ctx:
    def __init__(self):
        import torch
        import lpips
        import cv2
        from common import REC_IMG, cams, vmask
        from gsm_train import ssim
        self.torch, self.cv2, self.REC_IMG, self.ssim = torch, cv2, REC_IMG, ssim
        kf, _, K, (W, H), c0 = cams()
        self.K = K; self.W, self.H = W, H; self.vm = vmask(c0, W, H)
        self.Kt = torch.from_numpy(K).float().cuda()[None]
        self.mt = torch.from_numpy(self.vm).float().cuda()[..., None]
        blk, wht = tile_masks(self.vm)
        if blk.sum() == 0 or wht.sum() == 0 or (blk & wht).any() or not np.array_equal(blk | wht, self.vm):
            die("checkerboard tile masks are not a complementary split of the valid mask")
        self.n_black, self.n_white = int(blk.sum()), int(wht.sum())
        self.mb = torch.from_numpy(blk).float().cuda()[..., None]     # fit pixels
        self.mw = torch.from_numpy(wht).float().cuda()[..., None]     # score pixels
        self.lp = lpips.LPIPS(net="alex", verbose=False).cuda()
        for p_ in self.lp.parameters():
            p_.requires_grad_(False)

    def photo(self, f):
        p = self.REC_IMG / f"{f:05d}.jpg"
        im = self.cv2.imread(str(p))
        if im is None:
            die(f"photo missing / unreadable: {p}")
        return self.torch.from_numpy(self.cv2.cvtColor(im, self.cv2.COLOR_BGR2RGB)).float().div(255).cuda()

    def render(self, mp, vmat, mode="RGB"):
        """the ruler rasterizer call (r_v2.Map._render / r_heldout.render_fn), viewmat = torch (1,4,4), gradients allowed."""
        from gsplat import rasterization, rasterization_2dgs
        if mp.surfel:
            r = rasterization_2dgs(mp.m, mp.q, mp.s, mp.o, mp.sh, vmat, self.Kt, mp.W, mp.H, sh_degree=mp.deg, render_mode=mode,
                                   near_plane=0.02, far_plane=20.0)
        else:
            r = rasterization(mp.m, mp.q, mp.s, mp.o, mp.sh, vmat, self.Kt, mp.W, mp.H, sh_degree=mp.deg, render_mode=mode,
                              near_plane=0.02, far_plane=20.0, packed=False, rasterize_mode=mp.mode)
        out = r[0][0]; al = r[1][0, ..., 0]; rgb = out[..., :3]
        if mp.isp is not None:
            rgb = mp.isp.apply(rgb, None)
        return rgb.clamp(0, 1), (out[..., 3] if mode == "RGB+ED" else None), al

    def median_depth(self, mp, V0):
        torch = self.torch
        with torch.no_grad():
            _, ed, al = self.render(mp, V0, "RGB+ED")
            ok = (self.mt[..., 0] > 0.5) & (al > 0.5)
            if int(ok.sum()) < 100:
                return 2.0, False
            return float(torch.median(ed[ok])), True

    def loss(self, rgb, g):
        """fit loss on BLACK-tile valid px only: 0.8 L1 (mean over black px & channels) + 0.2 (1 - SSIM map mean over black px);
        every non-black pixel of the render is replaced by the photo, so white / border pixels carry no gradient."""
        mb = self.mb
        x = rgb * mb + g * (1 - mb)
        nb = mb.sum()
        l1 = ((x - g).abs() * mb).sum() / (nb * 3)
        sm = ssim_map(x.permute(2, 0, 1)[None], g.permute(2, 0, 1)[None])[0].mean(0)      # H x W (channel mean)
        ss = 1 - (sm * mb[..., 0]).sum() / nb
        return W_L1 * l1 + W_DSSIM * ss

    def score(self, rgb, g, al_fit=False):
        """ruler metrics: LPIPS on border-filled image, PSNR on valid px (r_heldout / r_v2.g2), psnr_al (r_v2.g2) if al_fit."""
        torch, mt = self.torch, self.mt
        with torch.no_grad():
            xm = rgb * mt + g * (1 - mt); x, y = xm.permute(2, 0, 1)[None], g.permute(2, 0, 1)[None]
            o = dict(lpips=float(self.lp(x * 2 - 1, y * 2 - 1)))
            se = (((rgb - g) ** 2).mean(-1) * mt[..., 0]).sum() / mt.sum()
            o["psnr"] = float(-10 * torch.log10(se))
            mw = self.mw[..., 0]
            sew = (((rgb - g) ** 2).mean(-1) * mw).sum() / mw.sum()
            o["psnr_w"] = float(-10 * torch.log10(sew))                                  # white-tile valid px only
            o["l1_w"] = float(((rgb - g).abs().mean(-1) * mw).sum() / mw.sum())
            if al_fit:
                vv = mt[..., 0] > 0.5; A = rgb[vv]; B = g[vv]; ral = torch.empty_like(A)
                for k in range(3):
                    X = torch.stack([A[:, k], torch.ones_like(A[:, k])], 1); sol = torch.linalg.lstsq(X, B[:, k:k + 1]).solution
                    ral[:, k] = (X @ sol)[:, 0]
                o["psnr_al"] = float(-10 * torch.log10(((ral - B) ** 2).mean()))
            return o

    def optimise(self, mp, V0, g):
        """Adam on xi (start 0) for STEPS steps; returns best-loss iterate (numpy 6), its E (4x4), loss_0, best loss, best iter."""
        torch = self.torch
        w = torch.zeros(3, device="cuda", requires_grad=True); rho = torch.zeros(3, device="cuda", requires_grad=True)
        opt = torch.optim.Adam([{"params": [w], "lr": LR_ROT}, {"params": [rho], "lr": LR_TRANS}])
        best = (math.inf, None, -1); l0 = None; g0 = 0.0
        for it in range(STEPS + 1):
            xi = torch.cat([w, rho])
            vm = (se3_exp(xi) @ V0[0])[None]
            rgb, _, _ = self.render(mp, vm)
            L = self.loss(rgb, g); lv = float(L)
            if not math.isfinite(lv):
                die(f"non-finite loss at iter {it}")
            if it == 0:
                l0 = lv
            if lv < best[0]:
                best = (lv, xi.detach().clone(), it)
            if it == STEPS:
                break
            opt.zero_grad(set_to_none=True); L.backward()
            for p_ in (w, rho):
                if p_.grad is None or not torch.isfinite(p_.grad).all():
                    die(f"no / non-finite gradient on the camera correction at iter {it} (viewmat gradient not flowing?)")
            if it == 0:
                g0 = float(torch.cat([w.grad, rho.grad]).norm())
            opt.step()
        self.last_grad0 = g0
        xb = best[1].double()
        E = se3_exp(xb).cpu().numpy()
        return best[1].cpu().numpy().astype(float), E, l0, best[0], best[2]


def stats(v):
    v = np.asarray(v, float); v = v[np.isfinite(v)]
    if not len(v):
        return dict(n=0)
    return dict(n=int(len(v)), mean=float(v.mean()), median=float(np.median(v)), min=float(v.min()), max=float(v.max()))


KEYS = ("rot_deg", "trans_mm", "shift_px", "d_lpips", "d_psnr", "d_psnr_w", "d_l1_w", "d_psnr_al")


def agg(rows):
    return {k: stats([r[k] for r in rows if k in r]) for k in KEYS if any(k in r for r in rows)}


def run_frame(cx, mp, f, Tc2w, al_fit, target=None, start=None):
    """one frame: before score at the BA pose, optimise, after score. start = optional camera-frame 4x4 applied before xi (K1)."""
    torch = cx.torch
    V0np = np.linalg.inv(Tc2w)
    if start is not None:
        V0np = start @ V0np
    V0 = torch.from_numpy(V0np).float().cuda()[None]
    Vba = torch.from_numpy(np.linalg.inv(Tc2w)).float().cuda()[None]
    g = cx.photo(f) if target is None else target
    depth, dok = cx.median_depth(mp, Vba)
    with torch.no_grad():
        rgb0, _, _ = cx.render(mp, V0)
    before = cx.score(rgb0, g, al_fit)
    xi, E, l0, lb, itb = cx.optimise(mp, V0, g)
    with torch.no_grad():
        rgb1, _, _ = cx.render(mp, torch.from_numpy(E @ V0np).float().cuda()[None])
    after = cx.score(rgb1, g, al_fit)
    row = dict(frame=int(f), median_depth_m=depth, depth_ok=dok, xi=[float(x) for x in xi], grad0_norm=cx.last_grad0, loss0=l0, loss_best=lb, best_iter=itb,
               before=before, after=after)
    row.update(pose_readings(E, cx.K, depth, cx.W, cx.H))
    row["d_lpips"] = after["lpips"] - before["lpips"]; row["d_psnr"] = after["psnr"] - before["psnr"]
    row["d_psnr_w"] = after["psnr_w"] - before["psnr_w"]; row["d_l1_w"] = after["l1_w"] - before["l1_w"]
    if al_fit:
        row["d_psnr_al"] = after["psnr_al"] - before["psnr_al"]
    return row, E, V0np


def main():
    t_start = time.time()
    args = dict(DEFAULTS)
    for s in sys.argv[1:]:
        if "=" not in s:
            die(f"bad argument {s!r} (expected key=value)")
        k, v = s.split("=", 1)
        if k not in args:
            die(f"unknown key {k!r} (known: {list(args)})")
        args[k] = v
    out = Path(args["out"])
    for k in ("twin_s0", "twin_s1", "base_s0"):
        if not Path(args[k]).is_file():
            die(f"missing map {k}: {args[k]}")
    for p in list(STORED_G2.values()):
        if not Path(p).is_file():
            die(f"missing stored ruler json {p}")
    if not out.is_dir():
        die(f"output dir missing: {out}")

    import torch
    if not torch.cuda.is_available():
        die("CUDA not available")
    import r_v2
    from common import POSES_ALL, partner_frames
    r_v2.check_frozen()
    cx = Ctx(); W, H = cx.W, cx.H

    # ---- frame sets (r_heldout G1; r_v2.g2 open chunks)
    fr_all, TF1 = partner_frames(); g1 = [f for f, k in fr_all if k == "partner"]
    if len(g1) != 161:
        die(f"G1 has {len(g1)} frames, expected 161")
    ch = json.loads((r_v2.RV / "chunks.json").read_text()); PA = np.load(POSES_ALL)
    TF2 = {int(f): PA["T"][k] for k, f in enumerate(PA["frames"]) if PA["src"][k] == "ba"}
    g2 = [(ci, c["kind"], int(f)) for ci, c in enumerate(ch["chunks"]) if c["box"] == "open" for f in c["test_frames"]]
    stored = {m: json.loads(Path(p).read_text()) for m, p in STORED_G2.items()}
    for m, s in stored.items():
        sf = [(int(x["chunk"]), int(x["frame"])) for x in s["open"]["per"]]
        if sf != [(ci, f) for ci, _, f in g2]:
            die(f"G2 frame list differs from {STORED_G2[m]}: stored {sf} vs chunks.json {[(ci, f) for ci, _, f in g2]}")
    if len(g2) != 30:
        die(f"G2 has {len(g2)} frames, expected 30")
    log(f"G1 {len(g1)} frames, G2 {len(g2)} frames; Kr fx {cx.K[0, 0]:.2f}; steps {STEPS} lr rot {LR_ROT} trans {LR_TRANS}")

    res = dict(made=None, script=str(Path(__file__).resolve()), gate=str(R / "c30/GATE.md"), rules=__doc__,
               constants=dict(STEPS=STEPS, LR_ROT=LR_ROT, LR_TRANS=LR_TRANS, W_L1=W_L1, W_DSSIM=W_DSSIM, K1_YAW_DEG=K1_YAW_DEG,
                              K1_POSE_TOL_DEG=K1_POSE_TOL_DEG, K1_SCORE_TOL_DB=K1_SCORE_TOL_DB, K2_SHIFT_TOL_PX=K2_SHIFT_TOL_PX, N_CTRL=N_CTRL,
                              DEC_SHIFT_PX=DEC_SHIFT_PX, DEC_GAIN_DB=DEC_GAIN_DB, NULL_MULT=NULL_MULT, UNCLEAR_LO=UNCLEAR_LO,
                              UNCLEAR_HI=UNCLEAR_HI, G2_NOTE_DB=G2_NOTE_DB, TILE=TILE, STORED_TOL=STORED_TOL, GRID=GRID,
                              n_black_px=cx.n_black, n_white_px=cx.n_white,
                              fit_loss="0.8 L1 + 0.2 (1 - SSIM map) averaged over black-tile valid px; non-black px of the render "
                                       "replaced by the photo before SSIM (no gradient from white / border px)",
                              adam="betas (0.9, 0.999), eps 1e-8, per-component lr", best_iterate="lowest loss of iterates 0..STEPS"),
               inputs=dict(maps={k: args[k] for k in ("twin_s0", "twin_s1", "base_s0")}, stored_g2={k: str(v) for k, v in STORED_G2.items()},
                           chunks=str(r_v2.RV / "chunks.json"), poses=str(POSES_ALL), images=str(cx.REC_IMG), stored_g1=str(STORED_G1),
                           gyro=str(RS_JSON)),
               env=dict(torch=torch.__version__, gsplat=__import__("gsplat").__version__, gpu=torch.cuda.get_device_name(0),
                        R_NO_ISP=os.environ.get("R_NO_ISP")))

    # ================= controls on base_s0 + G1
    mp = r_v2.Map(args["base_s0"]); res["info_base_s0"] = mp.info
    log("loaded base_s0", mp.info)
    ctrl_idx = np.linspace(0, len(g1) - 1, N_CTRL).round().astype(int); ctrl_fr = [g1[i] for i in ctrl_idx]
    cache = {}
    k1rows, k2rows = [], []
    a = math.radians(K1_YAW_DEG); Ry = np.eye(4); Ry[:3, :3] = [[math.cos(a), 0, math.sin(a)], [0, 1, 0], [-math.sin(a), 0, math.cos(a)]]
    for f in ctrl_fr:
        t0 = time.time()
        ru, Eu, _ = run_frame(cx, mp, f, TF1[f], False); cache[f] = ru
        rk, Ek, _ = run_frame(cx, mp, f, TF1[f], False, start=Ry)
        Ftot = Ek @ Ry                                   # total camera-frame correction from the BA pose
        dpose = rot_angle_deg(Ftot[:3, :3] @ Eu[:3, :3].T)
        k1rows.append(dict(frame=int(f), pose_diff_deg=dpose, trans_diff_mm=float(np.linalg.norm(Ftot[:3, 3] - Eu[:3, 3]) * 1000),
                           psnr_unpert_opt=ru["after"]["psnr"], psnr_k1_opt=rk["after"]["psnr"],
                           score_diff_db=abs(rk["after"]["psnr"] - ru["after"]["psnr"]), lpips_unpert_opt=ru["after"]["lpips"],
                           lpips_k1_opt=rk["after"]["lpips"], start_shift_px=pixel_shift(Ry, cx.K, ru["median_depth_m"], W, H),
                           start_psnr=rk["before"]["psnr"], residual_yaw_rot_deg=rot_angle_deg(Ftot[:3, :3]),
                           psnr_w_before_ba=ru["before"]["psnr_w"], psnr_w_unpert_opt=ru["after"]["psnr_w"], psnr_w_k1_opt=rk["after"]["psnr_w"],
                           d_psnr_w_plain=ru["d_psnr_w"], d_psnr_w_k1=rk["after"]["psnr_w"] - ru["before"]["psnr_w"],
                           k2b_diff_db=ru["d_psnr_w"] - (rk["after"]["psnr_w"] - ru["before"]["psnr_w"])))
        with torch.no_grad():
            tgt, _, _ = cx.render(mp, torch.from_numpy(np.linalg.inv(TF1[f])).float().cuda()[None])
        r2, _, _ = run_frame(cx, mp, f, TF1[f], False, target=tgt.detach().clone())
        k2rows.append(dict(frame=int(f), shift_px=r2["shift_px"], rot_deg=r2["rot_deg"], trans_mm=r2["trans_mm"], best_iter=r2["best_iter"],
                           loss0=r2["loss0"], loss_best=r2["loss_best"]))
        log(f"ctrl f{f}: K1 pose diff {dpose:.4f} deg, score diff {k1rows[-1]['score_diff_db']:.3f} dB | K2 shift {r2['shift_px']:.4f} px "
            f"| {time.time() - t0:.1f} s")
    if all(cache[f]["grad0_norm"] == 0.0 for f in ctrl_fr):
        die("camera-correction gradient is exactly zero on every control photo frame: viewmat gradient is not flowing")
    k1_pose_med = float(np.median([r["pose_diff_deg"] for r in k1rows])); k1_score_med = float(np.median([r["score_diff_db"] for r in k1rows]))
    k2_med = float(np.median([r["shift_px"] for r in k2rows]))
    K1 = dict(pass_=bool(k1_pose_med < K1_POSE_TOL_DEG and k1_score_med < K1_SCORE_TOL_DB), median_pose_diff_deg=k1_pose_med,
              median_score_diff_db=k1_score_med, max_score_diff_db=float(max(r["score_diff_db"] for r in k1rows)),
              median_start_shift_px=float(np.median([r["start_shift_px"] for r in k1rows])),
              expected_centre_shift_px=float(cx.K[0, 0] * math.tan(a)), frames=k1rows,
              rule=f"median pose diff < {K1_POSE_TOL_DEG} deg AND median |PSNR diff| < {K1_SCORE_TOL_DB} dB")
    K2 = dict(pass_=bool(k2_med < K2_SHIFT_TOL_PX), median_shift_px=k2_med, frames=k2rows, rule=f"median shift < {K2_SHIFT_TOL_PX} px")
    K1["pass"] = K1.pop("pass_"); K2["pass"] = K2.pop("pass_")
    k2b_d = np.array([r["k2b_diff_db"] for r in k1rows], float)
    null_sd = float(np.std(k2b_d, ddof=1)); null_max = float(np.abs(k2b_d).max())
    K2b = dict(null_spread_db=null_sd, null_max_abs_db=null_max, mean_diff_db=float(k2b_d.mean()), diffs_db=[float(x) for x in k2b_d],
               rule="diff = white-tile dPSNR(plain fit) - white-tile dPSNR(K1-perturbed fit), both vs the plain BA-pose before score "
                    "(= psnr_w after plain - psnr_w after K1); null_spread_db = sample SD (ddof 1) over the 10 control frames")
    res["controls"] = dict(K1=K1, K2=K2, K2b=K2b, frames=[int(f) for f in ctrl_fr])
    log(f"K1 {'PASS' if K1['pass'] else 'FAIL'} (median pose diff {k1_pose_med:.4f} deg, score diff {k1_score_med:.4f} dB); "
        f"K2 {'PASS' if K2['pass'] else 'FAIL'} (median shift {k2_med:.4f} px); K2b null spread SD {null_sd:.4f} dB, max |d| {null_max:.4f} dB")

    rows1 = []
    for i, f in enumerate(g1):
        if f in cache:
            r = cache[f]
        else:
            r, _, _ = run_frame(cx, mp, f, TF1[f], False)
        rows1.append(r)
        if i % 10 == 0 or i == len(g1) - 1:
            log(f"G1 {i + 1}/{len(g1)} f{f}: rot {r['rot_deg']:.4f} deg trans {r['trans_mm']:.2f} mm shift {r['shift_px']:.3f} px "
                f"dLPIPS {r['d_lpips']:+.4f} dPSNR {r['d_psnr']:+.3f} | {time.time() - t_start:.0f} s")
    g1_before = {k: float(np.mean([r["before"][k] for r in rows1])) for k in ("lpips", "psnr", "psnr_w", "l1_w")}
    g1_after = {k: float(np.mean([r["after"][k] for r in rows1])) for k in ("lpips", "psnr", "psnr_w", "l1_w")}
    st1 = None
    if STORED_G1.is_file():
        st1 = json.loads(STORED_G1.read_text()).get("table", {}).get("base_s0")
    res["G1"] = dict(map="base_s0", n=len(rows1), before=g1_before, after=g1_after, overall=agg(rows1), per_frame=rows1,
                     stored_before=st1, stored_before_match=(None if st1 is None else bool(abs(st1["lpips"] - g1_before["lpips"]) < STORED_TOL)))
    log(f"G1 before LPIPS {g1_before['lpips']:.5f} (stored {None if st1 is None else st1['lpips']}) PSNR {g1_before['psnr']:.3f}; "
        f"after LPIPS {g1_after['lpips']:.5f} PSNR {g1_after['psnr']:.3f}")
    del mp; torch.cuda.empty_cache()

    # ================= G2 twin maps
    res["G2"] = {}
    gy = {}
    if RS_JSON.is_file():
        try:
            gy = {int(c["centre"]): c for c in json.loads(RS_JSON.read_text())["chunks"]}
        except Exception as e:   # record only
            log(f"gyro file unreadable ({e}); skipping correlation")
    for m in ("twin_s0", "twin_s1"):
        mp = r_v2.Map(args[m]); log("loaded", m, mp.info)
        rows = []
        for i, (ci, kind, f) in enumerate(g2):
            r, _, _ = run_frame(cx, mp, f, TF2[f], True); r["chunk"] = ci; r["kind"] = kind; rows.append(r)
            log(f"G2 {m} {i + 1}/30 c{ci} f{f}: rot {r['rot_deg']:.4f} deg trans {r['trans_mm']:.2f} mm shift {r['shift_px']:.3f} px "
                f"dLPIPS {r['d_lpips']:+.4f} dPSNR {r['d_psnr']:+.3f} | {time.time() - t_start:.0f} s")
        before = {k: float(np.mean([r["before"][k] for r in rows])) for k in ("lpips", "psnr", "psnr_al", "psnr_w", "l1_w")}
        after = {k: float(np.mean([r["after"][k] for r in rows])) for k in ("lpips", "psnr", "psnr_al", "psnr_w", "l1_w")}
        sv = stored[m]["open"]
        print(f"{now()} {m} BEFORE open-mean LPIPS {before['lpips']:.6f} vs stored {sv['lpips']:.6f} "
              f"(PSNR {before['psnr']:.4f} vs {sv['psnr']:.4f}, psnr_al {before['psnr_al']:.4f} vs {sv['psnr_al']:.4f})", flush=True)
        if not abs(before["lpips"] - sv["lpips"]) <= STORED_TOL:
            die(f"{m}: BEFORE G2 open-mean LPIPS {before['lpips']:.6f} does not reproduce stored {sv['lpips']:.6f} (tol {STORED_TOL})")
        chunks = {}
        for ci in sorted({r["chunk"] for r in rows}):
            rr = [r for r in rows if r["chunk"] == ci]; c = ch["chunks"][ci]
            chunks[str(ci)] = dict(kind=c["kind"], centre=c["centre"], frames=[r["frame"] for r in rr], **agg(rr))
            if c["centre"] in gy:
                chunks[str(ci)]["gyro_rate_dps_median"] = gy[c["centre"]].get("gyro_rate_dps_median")
                chunks[str(ci)]["gyro_rs_shift_px_median"] = gy[c["centre"]].get("gyro_all_frames", {}).get("median")
        corr = None
        xs = [(chunks[k]["shift_px"]["median"], chunks[k].get("gyro_rate_dps_median")) for k in chunks]
        if all(x[1] is not None for x in xs) and len(xs) >= 3:
            a_, b_ = np.array([x[0] for x in xs]), np.array([x[1] for x in xs], float)
            corr = dict(n_chunks=len(xs), pearson_chunk_median_shift_vs_gyro_rate=float(np.corrcoef(a_, b_)[0, 1]),
                        note="record only; n = 6 chunks; gyro = c25 rs.json gyro_rate_dps_median (total rate, not yaw only)")
        res["G2"][m] = dict(n=len(rows), before=before, after=after, stored_before=dict(lpips=sv["lpips"], psnr=sv["psnr"], psnr_al=sv["psnr_al"]),
                            overall=agg(rows), chunks=chunks, gyro_corr=corr, info=mp.info, per_frame=rows)
        del mp; torch.cuda.empty_cache()

    # ================= decision (GATE.md AMENDMENT 2026-12-01 00:42:05 - replaces the old DECISION RULE)
    void = not (K1["pass"] and K2["pass"])
    g1_shift = res["G1"]["overall"]["shift_px"]["median"]
    g1_gain_w = res["G1"]["overall"]["d_psnr_w"]["mean"]
    null_thr = NULL_MULT * null_sd
    unclear = bool(UNCLEAR_LO <= g1_shift <= UNCLEAR_HI)
    crit = dict(shift=bool(g1_shift >= DEC_SHIFT_PX), gain=bool(g1_gain_w >= DEC_GAIN_DB), above_null=bool(g1_gain_w > null_thr))
    ok = all(crit.values()) and not unclear
    g2w = {m: res["G2"][m]["overall"]["d_psnr_w"]["mean"] for m in ("twin_s0", "twin_s1")}
    g2_note = bool(all(g2w[m] >= G2_NOTE_DB for m in g2w))
    res["decision"] = dict(void=void, open_b07=None if void else bool(ok), unclear=None if void else unclear, criteria=crit,
                           g1_median_shift_px=g1_shift, g1_mean_d_psnr_w_db=g1_gain_w, null_spread_db=null_sd, null_max_abs_db=null_max,
                           null_threshold_db=null_thr, g1_mean_d_psnr_full_db=res["G1"]["overall"]["d_psnr"]["mean"],
                           g2_mean_d_psnr_w_db=g2w, g2_ruler_note=g2_note,
                           g2_median_shift_px={m: res["G2"][m]["overall"]["shift_px"]["median"] for m in g2w},
                           g2_mean_d_lpips={m: res["G2"][m]["overall"]["d_lpips"]["mean"] for m in g2w},
                           rule=f"G1 (base_s0) decides: open_b07 iff median shift_px >= {DEC_SHIFT_PX} AND mean white-tile dPSNR >= {DEC_GAIN_DB} dB "
                                f"AND mean white-tile dPSNR > {NULL_MULT:g} x K2b null_spread_db; median shift in [{UNCLEAR_LO}, {UNCLEAR_HI}] px -> "
                                f"unclear = true, open_b07 = false (repeat with 300 steps); G2 reading only: g2_ruler_note iff white-tile gain "
                                f">= {G2_NOTE_DB} dB in both twins (G2 never opens B07); void (open_b07 null) if K1 or K2 fails")
    res["void"] = void
    res["runtime_s"] = round(time.time() - t_start, 1); res["made"] = now()
    res["peak_gpu_mem_gb"] = round(torch.cuda.max_memory_allocated() / 2 ** 30, 2)
    wjson_atomic(out / "posediag.json", res)
    lines = [f"c30 pose-residual diagnosis  made {res['made']}  runtime {res['runtime_s']} s  ({Path(__file__).name})",
             f"controls: K1 {'PASS' if K1['pass'] else 'FAIL'} median pose diff {k1_pose_med:.4f} deg (< {K1_POSE_TOL_DEG}), "
             f"median score diff {k1_score_med:.4f} dB (< {K1_SCORE_TOL_DB}); K2 {'PASS' if K2['pass'] else 'FAIL'} median shift {k2_med:.4f} px (< {K2_SHIFT_TOL_PX}); "
             f"K2b null spread SD {null_sd:.4f} dB, max |d| {null_max:.4f} dB",
             f"fit on black {TILE} px tiles ({cx.n_black} px), score on white tiles ({cx.n_white} px)"]
    ov = res["G1"]["overall"]
    lines.append(f"G1 base_s0 (DECIDES): white-tile PSNR {g1_before['psnr_w']:.3f} -> {g1_after['psnr_w']:.3f} (mean d {ov['d_psnr_w']['mean']:+.3f} dB), "
                 f"white L1 {g1_before['l1_w']:.5f} -> {g1_after['l1_w']:.5f}; full-image LPIPS {g1_before['lpips']:.4f} -> {g1_after['lpips']:.4f}, "
                 f"PSNR {g1_before['psnr']:.3f} -> {g1_after['psnr']:.3f}; shift median {ov['shift_px']['median']:.3f} px")
    for m in ("twin_s0", "twin_s1"):
        o = res["G2"][m]; ov = o["overall"]
        lines.append(f"G2 {m} (reading): white-tile PSNR d {ov['d_psnr_w']['mean']:+.3f} dB, white L1 d {ov['d_l1_w']['mean']:+.5f}; "
                     f"full LPIPS {o['before']['lpips']:.4f} -> {o['after']['lpips']:.4f} (mean d {ov['d_lpips']['mean']:+.4f}), "
                     f"PSNR d {ov['d_psnr']['mean']:+.3f} dB, psnr_al d {ov['d_psnr_al']['mean']:+.3f} dB; shift median {ov['shift_px']['median']:.3f} px, "
                     f"rot median {ov['rot_deg']['median']:.4f} deg, trans median {ov['trans_mm']['median']:.2f} mm")
    d = res["decision"]
    lines.append(f"DECISION: void={void} open_b07={d['open_b07']} unclear={d['unclear']} (G1 shift {g1_shift:.3f} px >= {DEC_SHIFT_PX}: "
                 f"{crit['shift']}; gain {g1_gain_w:+.3f} dB >= {DEC_GAIN_DB}: {crit['gain']}; > {NULL_MULT:g} x null {null_thr:.3f} dB: "
                 f"{crit['above_null']}); g2_ruler_note={g2_note} (white gain >= {G2_NOTE_DB} dB in both twins)")
    wtext_atomic(out / "summary.txt", "\n".join(lines) + "\n")
    print("\n".join(lines), flush=True)


if __name__ == "__main__":
    main()

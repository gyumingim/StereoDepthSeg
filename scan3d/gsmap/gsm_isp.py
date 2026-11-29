#!/usr/bin/env python3
"""appear_20261129 E1: per-image appearance correction for gsm_train.py --isp (default off -> old runs reproduce).

  ppisp     pure-torch port of nv-tlabs/ppisp (Apache-2.0, commit a2473680 2026-09-23) tests/torch_reference.py
            (ppisp_apply_torch + _get_homography_torch) and tests/test_regularization_loss.py (regulariser), PPISPConfig defaults:
            per-frame exposure (log2), per-camera per-channel vignetting (centre + 3 radial alphas, falloff clamp 0..1),
            per-frame colour homography (8 latent, ZCA block), per-camera per-channel CRF (toe / shoulder / gamma / centre).
            Adam lr 2e-3 eps 1e-15, linear warmup 500 steps from 0.01, exponential decay to 0.01 over 30k steps.
            NOT ported: the CNN controller (novel views get identity per-frame corrections, = PPISP with use_controller False),
            the CUDA kernel (the official torch reference is used instead; the CRF dead-zone gradient is approximated by clamping
            the base at 1e-6). One camera (index 0).
  bilagrid  bilateral grid (BilaRF, arXiv 2406.00448; gsplat examples lib_bilagrid layout, re-written here): per frame a
            12 x L8 x H16 x W16 grid of 3x4 affine matrices, identity init, guide = luma (0.299, 0.587, 0.114), trilinear
            grid_sample (align_corners True), out = A[:, :3] rgb + A[:, 3]; total-variation loss weight 10 on all grids;
            Adam lr 2e-3 eps 1e-15, linear warmup 1000 steps from 0.01, exponential decay to 0.01 over the run.
apply(rgb, frame)       : training / corrected render (rgb H x W x 3 in 0..1).
apply(rgb, None)        : novel view = per-camera effects only (ppisp: vignetting + CRF; bilagrid: identity).
canonical(rgb)          : rendering used for appear R4 (ppisp: CRF only, no vignetting, identity frame; bilagrid: identity).
"""
import math

import torch
import torch.nn.functional as Fn

_PINV = torch.block_diag(
    torch.tensor([[0.0480542, -0.0043631], [-0.0043631, 0.0481283]]),   # blue
    torch.tensor([[0.0580570, -0.0179872], [-0.0179872, 0.0431061]]),   # red
    torch.tensor([[0.0433336, -0.0180537], [-0.0180537, 0.0580500]]),   # green
    torch.tensor([[0.0128369, -0.0034654], [-0.0034654, 0.0128158]]),   # neutral
).float()


def _sched(opt, warm, steps_decay):
    g = 0.01 ** (1.0 / max(1, steps_decay))
    return torch.optim.lr_scheduler.SequentialLR(opt, [torch.optim.lr_scheduler.LinearLR(opt, start_factor=0.01, total_iters=warm),
                                                       torch.optim.lr_scheduler.ExponentialLR(opt, gamma=g)], milestones=[warm])


class PPISP(torch.nn.Module):
    W_EXP, W_VC, W_VCH, W_VNP, W_COL, W_CRF = 1.0, 0.02, 0.1, 0.01, 1.0, 0.1

    def __init__(self, n_frames, W, H, steps, dev="cuda"):
        super().__init__()
        self.W, self.H = W, H
        self.exposure = torch.nn.Parameter(torch.zeros(n_frames, device=dev))
        self.vig = torch.nn.Parameter(torch.zeros(1, 3, 5, device=dev))
        self.color = torch.nn.Parameter(torch.zeros(n_frames, 8, device=dev))
        sp_inv = lambda x, mn: math.log(math.expm1(max(1e-5, x - mn)))  # noqa: E731
        crf = torch.tensor([sp_inv(1.0, 0.3), sp_inv(1.0, 0.3), sp_inv(1.0, 0.1), 0.0], device=dev)
        self.crf = torch.nn.Parameter(crf.view(1, 1, 4).repeat(1, 3, 1).contiguous())
        self.register_buffer("pinv", _PINV.to(dev), persistent=False)
        ys, xs = torch.meshgrid(torch.arange(H, device=dev) + 0.5, torch.arange(W, device=dev) + 0.5, indexing="ij")
        m = float(max(W, H))
        self.register_buffer("uv", torch.stack([(xs - W * 0.5) / m, (ys - H * 0.5) / m], -1), persistent=False)   # H x W x 2
        self.opt = torch.optim.Adam(self.parameters(), lr=2e-3, eps=1e-15)
        self.sch = _sched(self.opt, 500, 30000)

    def homography(self, f):
        o = self.color[f] @ self.pinv; dev = o.device
        bd, rd, gd, nd = o[0:2], o[2:4], o[4:6], o[6:8]; one = torch.ones((), device=dev)
        t_b = torch.stack([bd[0], bd[1], one]); t_r = torch.stack([1 + rd[0], rd[1], one]); t_g = torch.stack([gd[0], 1 + gd[1], one])
        t_n = torch.stack([1 / 3 + nd[0], 1 / 3 + nd[1], one])
        T = torch.stack([t_b, t_r, t_g], 1); z = torch.zeros((), device=dev)
        sk = torch.stack([torch.stack([z, -t_n[2], t_n[1]]), torch.stack([t_n[2], z, -t_n[0]]), torch.stack([-t_n[1], t_n[0], z])])
        M = sk @ T; r0, r1, r2 = M[0], M[1], M[2]
        l01, l02, l12 = torch.linalg.cross(r0, r1), torch.linalg.cross(r0, r2), torch.linalg.cross(r1, r2)
        n01, n02, n12 = (l01 * l01).sum(), (l02 * l02).sum(), (l12 * l12).sum()
        lam = torch.where(n01 >= n02, torch.where(n01 >= n12, l01, l12), torch.where(n02 >= n12, l02, l12))
        Sinv = torch.tensor([[-1.0, -1.0, 1.0], [1.0, 0.0, 0.0], [0.0, 1.0, 0.0]], device=dev)
        Hm = T @ torch.diag(lam) @ Sinv
        return Hm / (Hm[2, 2] + 1e-10)

    def _vignette(self, rgb):
        out = []
        for ch in range(3):
            p = self.vig[0, ch]; d = self.uv - p[:2]; r2 = (d * d).sum(-1); fo = torch.ones_like(r2); rp = r2
            for a in p[2:]:
                fo = fo + a * rp; rp = rp * r2
            out.append(rgb[..., ch] * fo.clamp(0, 1))
        return torch.stack(out, -1)

    def _color(self, rgb, f):
        Hm = self.homography(f); I = rgb.sum(-1, keepdim=True)
        rgi = torch.cat([rgb[..., 0:1], rgb[..., 1:2], I], -1) @ Hm.T
        rgi = rgi * (I / (rgi[..., 2:3] + 1e-5))
        return torch.stack([rgi[..., 0], rgi[..., 1], rgi[..., 2] - rgi[..., 0] - rgi[..., 1]], -1)

    def _crf(self, rgb):
        rgb = rgb.clamp(0, 1); out = []
        for ch in range(3):
            c = self.crf[0, ch]
            toe, sh, gam, cen = 0.3 + Fn.softplus(c[0]), 0.3 + Fn.softplus(c[1]), 0.1 + Fn.softplus(c[2]), torch.sigmoid(c[3])
            lerp = toe + cen * (sh - toe); a = sh * cen / lerp; b = 1 - a; x = rgb[..., ch]
            lo = a * torch.pow((x / cen).clamp(min=1e-6), toe); hi = 1 - b * torch.pow(((1 - x) / (1 - cen)).clamp(min=1e-6), sh)
            y = torch.where(x <= cen, lo, hi); pos = y > 0
            out.append(torch.where(pos, torch.pow(torch.where(pos, y, torch.ones_like(y)), gam), torch.zeros_like(y)))
        return torch.stack(out, -1)

    def apply(self, rgb, f):
        if f is not None:
            rgb = rgb * torch.pow(torch.tensor(2.0, device=rgb.device), self.exposure[f])
        rgb = self._vignette(rgb)
        if f is not None:
            rgb = self._color(rgb, f)
        return self._crf(rgb)

    def canonical(self, rgb):
        return self._crf(rgb)

    def reg(self):
        l = self.W_EXP * Fn.smooth_l1_loss(self.exposure.mean(), torch.zeros((), device=self.exposure.device), beta=0.1)
        l = l + self.W_VC * (self.vig[:, :, :2] ** 2).sum(-1).mean() + self.W_VNP * Fn.relu(self.vig[:, :, 2:]).mean()
        l = l + self.W_VCH * self.vig.var(dim=1, unbiased=False).mean()
        cm = (self.color @ self.pinv).mean(0)
        l = l + self.W_COL * Fn.smooth_l1_loss(cm, torch.zeros_like(cm), beta=0.005)
        return l + self.W_CRF * self.crf.var(dim=1, unbiased=False).mean()

    def step(self):
        self.opt.step(); self.opt.zero_grad(set_to_none=True); self.sch.step()

    def summary(self):
        with torch.no_grad():
            e = self.exposure.detach().cpu()
            return dict(kind="ppisp", exposure_log2_sd=float(e.std()), exposure_log2_min=float(e.min()), exposure_log2_max=float(e.max()),
                        color_latent_abs_mean=float(self.color.abs().mean()), vig=self.vig.detach().cpu().tolist(), crf=self.crf.detach().cpu().tolist())


class BilaGrid(torch.nn.Module):
    TV_W = 10.0

    def __init__(self, n_frames, W, H, steps, dev="cuda", gx=16, gy=16, gl=8):
        super().__init__()
        idt = torch.tensor([1.0, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1, 0], device=dev)
        self.grids = torch.nn.Parameter(idt.view(1, 12, 1, 1, 1).repeat(n_frames, 1, gl, gy, gx).contiguous())
        ys, xs = torch.meshgrid(torch.linspace(-1, 1, H, device=dev), torch.linspace(-1, 1, W, device=dev), indexing="ij")
        self.register_buffer("xy", torch.stack([xs, ys], -1), persistent=False)   # H x W x 2
        self.opt = torch.optim.Adam(self.parameters(), lr=2e-3, eps=1e-15)
        self.sch = _sched(self.opt, 1000, steps)

    def apply(self, rgb, f):
        if f is None:
            return rgb
        H, W = rgb.shape[:2]
        g = (rgb * torch.tensor([0.299, 0.587, 0.114], device=rgb.device)).sum(-1, keepdim=True).clamp(0, 1) * 2 - 1
        coord = torch.cat([self.xy, g], -1)[None, None]                       # 1 x 1 x H x W x 3 (x, y, z=guide)
        A = Fn.grid_sample(self.grids[f:f + 1], coord, mode="bilinear", align_corners=True, padding_mode="border")   # 1 x 12 x 1 x H x W
        A = A[0, :, 0].permute(1, 2, 0).reshape(H, W, 3, 4)
        return (A[..., :3] @ rgb[..., None])[..., 0] + A[..., 3]

    def canonical(self, rgb):
        return rgb

    def reg(self):
        x = self.grids
        return self.TV_W * (((x[:, :, 1:] - x[:, :, :-1]) ** 2).mean() + ((x[:, :, :, 1:] - x[:, :, :, :-1]) ** 2).mean()
                            + ((x[..., 1:] - x[..., :-1]) ** 2).mean())

    def step(self):
        self.opt.step(); self.opt.zero_grad(set_to_none=True); self.sch.step()

    def summary(self):
        with torch.no_grad():
            idt = torch.tensor([1.0, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1, 0], device=self.grids.device).view(1, 12, 1, 1, 1)
            d = (self.grids - idt).abs()
            return dict(kind="bilagrid", dev_from_identity_mean=float(d.mean()), dev_from_identity_p99=float(torch.quantile(d.flatten()[::97], 0.99)))


def make(kind, n_frames, W, H, steps, dev="cuda"):
    if not kind:
        return None
    return dict(ppisp=PPISP, bilagrid=BilaGrid)[kind](n_frames, W, H, steps, dev)


def load(kind, state, n_frames, W, H, dev="cuda"):
    m = make(kind, n_frames, W, H, 1, dev); m.load_state_dict(state); return m

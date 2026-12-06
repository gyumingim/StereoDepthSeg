"""surface_20261205 MonoSDF v2 loss (floor fix). Same as upstream model.loss.MonoSDFLoss except the DEPTH term:
  v1 (upstream): scale-and-shift-invariant MSE (MiDaS) on 1024 random px of one image: per batch a scale a and shift b are fitted
                 (a * d_pred + b ~ 50 * d_gt + 0.5) before the residual, + 0.5 x gradient term, weight 0.1. Our prior (MVSA plane v2 =
                 plane_v1/depth_pe2, metric, / r) is metric, but this loss can not see an absolute offset: in v1 the floor sank 3-7 cm
                 under its on-plane prior (prior median -0.1 cm vs mesh -1..-7 cm per frame, surface_20261205/monosdf_v2/floorchk/v1.json).
  v2           : METRIC L1 in metres on the same px and mask: |d_pred - d_gt| * depth_scale_m (d in MonoSDF normalised units, z-depth;
                 depth_scale_m = scene scale r of data/meta.json), mean over masked px, no scale / shift fit, weight from the conf.
Mask = upstream (data mask & a sign change of the SDF along the ray). All other terms unchanged.
Used through conf  loss_class = monosdf_metric_loss.MetricDepthMonoSDFLoss  with PYTHONPATH containing scan3d/surface."""
import torch
from model.loss import MonoSDFLoss


class MetricDepthMonoSDFLoss(MonoSDFLoss):
    def __init__(self, depth_scale_m=1.0, log_every=500, **kw):
        super().__init__(**kw)
        self.depth_scale_m = float(depth_scale_m); self.log_every = int(log_every)
        print(f"v2 metric depth loss: L1 in m, scale {self.depth_scale_m}, weight {self.depth_weight}", flush=True)

    def get_depth_loss(self, depth_pred, depth_gt, mask):
        m = mask.reshape(-1).float(); res = (depth_pred.reshape(-1) - depth_gt.reshape(-1)).abs() * self.depth_scale_m
        msum = m.sum()
        if msum < 1:
            return torch.tensor(0.0).cuda().float()
        return (res * m).sum() / msum

    def forward(self, model_outputs, ground_truth):
        out = super().forward(model_outputs, ground_truth)
        if self.step % self.log_every == 1:
            print(f"v2loss step {self.step - 1}: depth_l1_m {float(out['depth_loss'].detach()):.4f} rgb {float(out['rgb_loss'].detach()):.4f} "
                  f"eik {float(out['eikonal_loss'].detach()):.4f} n_l1 {float(out['normal_l1']):.4f} n_cos {float(out['normal_cos'].detach()):.4f} total {float(out['loss'].detach()):.4f}", flush=True)
        return out

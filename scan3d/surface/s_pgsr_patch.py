#!/usr/bin/env python3
"""surface_20261205 task B: make PGSR/train_sf.py = upstream PGSR train.py + three additions (upstream files untouched), and a pytorch3d shim
(PGSR imports pytorch3d only for quaternion_to_matrix; shim = the standard formula, avoids building pytorch3d for sm_120).
Additions (all OFF unless the flags are given; priors from s_pgsr_data.py OUT/priors/<image_name>.npz):
 1. --prior_dir DIR : photo loss (L1 + SSIM) computed on image * M and gt * M (M = image-valid mask, our undistortion border is black).
 2. --depth_prior_w w : + w_t * mean_valid |plane_depth - D| / D   (D = MVSA plane-v2 depth), w_t decays linearly from w (iter 0) to
    w * --prior_final_mult (last iter); renders with return_plane=True from iter 1 when on (upstream only after single_view_weight_from_iter).
 3. --normal_prior_w w : + w_t * mean_valid (1 - cos(normalize(rendered_normal), N))  (N = MoGe-2 camera-frame normal, same OpenCV frame and
    camera-facing sign as PGSR's rendered_normal), valid = prior normal finite & rendered alpha > 0.5; same linear decay.
python s_pgsr_patch.py PGSR_SRC_DIR"""
import sys
from pathlib import Path

src = Path(sys.argv[1]); t = (src / "train.py").read_text()


def rep(old, new, count=1):
    global t
    assert t.count(old) == count, (old, t.count(old)); t = t.replace(old, new)


rep("def training(dataset, opt, pipe, testing_iterations, saving_iterations, checkpoint_iterations, checkpoint, debug_from):\n",
    """PRIOR = {}
def get_prior(name):
    if name not in PRIOR:
        d = np.load(os.path.join(SF.prior_dir, name + ".npz"))
        PRIOR[name] = dict(M=torch.from_numpy(d["M"].astype(np.float32)).cuda()[None],
                           D=torch.from_numpy(np.nan_to_num(d["D"].astype(np.float32), nan=0.0)).cuda(),
                           N=torch.from_numpy(np.nan_to_num(d["N"].astype(np.float32), nan=0.0)).permute(2, 0, 1).contiguous().cuda())
    return PRIOR[name]

def training(dataset, opt, pipe, testing_iterations, saving_iterations, checkpoint_iterations, checkpoint, debug_from):
""")
rep("""        render_pkg = render(viewpoint_cam, gaussians, pipe, bg, app_model=app_model,
                            return_plane=iteration>opt.single_view_weight_from_iter, return_depth_normal=iteration>opt.single_view_weight_from_iter)""",
    """        use_pr = SF.depth_prior_w > 0 or SF.normal_prior_w > 0
        render_pkg = render(viewpoint_cam, gaussians, pipe, bg, app_model=app_model,
                            return_plane=(iteration>opt.single_view_weight_from_iter) or use_pr, return_depth_normal=iteration>opt.single_view_weight_from_iter)
        if SF.prior_dir:
            pr = get_prior(viewpoint_cam.image_name); pm = pr["M"]
            image = image_m = render_pkg["render"] * pm; gt_image = gt_image * pm
            if 'app_image' in render_pkg:
                render_pkg['app_image'] = render_pkg['app_image'] * pm""")
rep("""        image, viewspace_point_tensor, visibility_filter, radii = \\
            render_pkg["render"], render_pkg["viewspace_points"], render_pkg["visibility_filter"], render_pkg["radii"]""",
    """        image, viewspace_point_tensor, visibility_filter, radii = \\
            render_pkg["render"], render_pkg["viewspace_points"], render_pkg["visibility_filter"], render_pkg["radii"]
        if SF.prior_dir:
            image = image * pm""")
rep("""        # single-view loss
        if iteration > opt.single_view_weight_from_iter:""",
    """        # surface_20261205 priors (light, linearly decayed)
        wdec = 1.0 - (1.0 - SF.prior_final_mult) * min(1.0, iteration / opt.iterations)
        if SF.depth_prior_w > 0:
            pd = render_pkg["plane_depth"].squeeze(); Dp = pr["D"]; vd = (Dp > 0.05) & (pr["M"][0] > 0)
            if vd.sum() > 100:
                dprior_loss = SF.depth_prior_w * wdec * ((pd[vd] - Dp[vd]).abs() / Dp[vd]).mean(); loss += dprior_loss
        if SF.normal_prior_w > 0:
            rn = torch.nn.functional.normalize(render_pkg["rendered_normal"], dim=0); Np = pr["N"]
            vn = (Np.abs().sum(0) > 0.5) & (pr["M"][0] > 0) & (render_pkg["rendered_distance"].squeeze() > 0)
            if vn.sum() > 100:
                nprior_loss = SF.normal_prior_w * wdec * (1.0 - (rn * Np).sum(0))[vn].mean(); loss += nprior_loss
        # single-view loss
        if iteration > opt.single_view_weight_from_iter:""")
rep("""    parser.add_argument("--start_checkpoint", type=str, default = None)
    args = parser.parse_args(sys.argv[1:])""",
    """    parser.add_argument("--start_checkpoint", type=str, default = None)
    parser.add_argument("--prior_dir", type=str, default="")
    parser.add_argument("--depth_prior_w", type=float, default=0.0)
    parser.add_argument("--normal_prior_w", type=float, default=0.0)
    parser.add_argument("--prior_final_mult", type=float, default=0.2)
    args = parser.parse_args(sys.argv[1:])
    SF = args""")
rep("    cmd = f'cp ./train.py {dataset.model_path}/'", "    cmd = f'cp ./train.py ./train_sf.py {dataset.model_path}/'")
(src / "train_sf.py").write_text(t)
shim = src.parent / "shim/pytorch3d"; shim.mkdir(parents=True, exist_ok=True); (shim / "__init__.py").write_text("")
(shim / "transforms.py").write_text('''import torch


def quaternion_to_matrix(quaternions):
    """(w, x, y, z) quaternions -> rotation matrices (same formula as pytorch3d.transforms.quaternion_to_matrix)."""
    r, i, j, k = torch.unbind(quaternions, -1)
    two_s = 2.0 / (quaternions * quaternions).sum(-1)
    o = torch.stack((1 - two_s * (j * j + k * k), two_s * (i * j - k * r), two_s * (i * k + j * r),
                     two_s * (i * j + k * r), 1 - two_s * (i * i + k * k), two_s * (j * k - i * r),
                     two_s * (i * k - j * r), two_s * (j * k + i * r), 1 - two_s * (i * i + j * j)), -1)
    return o.reshape(quaternions.shape[:-1] + (3, 3))
''')
print("ok", src / "train_sf.py")

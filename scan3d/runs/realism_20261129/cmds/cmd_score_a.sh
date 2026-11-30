cd /home/system/scanner/StereoDepthSeg-gsmap/scan3d; source $HOME/scanner/gsplat_env/env.sh; export OMP_NUM_THREADS=8 OPENBLAS_NUM_THREADS=8 MKL_NUM_THREADS=8 PYTHONUNBUFFERED=1; PY="taskset -c 0-7 nice -n 10 $HOME/scanner/gsmap_env/venv/bin/python -W ignore"
N=runs/gsmap_20261125_121801_v2; A=runs/appear_20261129/e1; R=runs/realism_20261129
G0=$N/ffsonly_ba2/b/gs/gaussians.pt; G1=runs/noise_floor_20261128/seed1/gs/gaussians.pt
$PY realism/r_v2.py score $R/v2/base base_s0=$G0 base_s1=$G1 base_s2=$R/seed2/gs/gaussians.pt lite400k_s0=$G0:lite400000 ppisp_s0=$A/ppisp_s0/gs/gaussians.pt bilagrid_s0=$A/bilagrid_s0/gs/gaussians.pt base_s3=$R/seed3/gs/gaussians.pt base_s4=$R/seed4/gs/gaussians.pt
# 11-30 v4: score_b r_v2 part had failed (same DINO/xformers bug, rc hidden by r_heldout rc 0) -> base_s3/s4 added here

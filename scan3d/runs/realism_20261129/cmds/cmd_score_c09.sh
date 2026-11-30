cd /home/system/scanner/StereoDepthSeg-gsmap/scan3d; source $HOME/scanner/gsplat_env/env.sh; export OMP_NUM_THREADS=8 OPENBLAS_NUM_THREADS=8 MKL_NUM_THREADS=8 PYTHONUNBUFFERED=1; PY="taskset -c 0-7 nice -n 10 $HOME/scanner/gsmap_env/venv/bin/python -W ignore"
R=runs/realism_20261129; N=runs/gsmap_20261125_121801_v2; G0=$N/ffsonly_ba2/b/gs/gaussians.pt; G1=runs/noise_floor_20261128/seed1/gs/gaussians.pt; set -e
$PY realism/r_v2.py score $R/v2/c09 c09_deg2=$R/c09/deg2/gaussians.pt c09_deg1=$R/c09/deg1/gaussians.pt
$PY realism/r_heldout.py $R/c09/heldout.json base_s0=$G0 base_s1=$G1 c09_deg2=$R/c09/deg2/gaussians.pt c09_deg1=$R/c09/deg1/gaussians.pt
$PY realism/r_views.py $R/c09/views_deg2 $R/c09/deg2/gaussians.pt; $PY realism/r_views.py $R/c09/views_deg1 $R/c09/deg1/gaussians.pt

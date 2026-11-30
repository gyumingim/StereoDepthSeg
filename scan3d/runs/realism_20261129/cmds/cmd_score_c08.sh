cd /home/system/scanner/StereoDepthSeg-gsmap/scan3d; source $HOME/scanner/gsplat_env/env.sh; export OMP_NUM_THREADS=8 OPENBLAS_NUM_THREADS=8 MKL_NUM_THREADS=8 PYTHONUNBUFFERED=1; PY="taskset -c 0-7 nice -n 10 $HOME/scanner/gsmap_env/venv/bin/python -W ignore"
R=runs/realism_20261129; N=runs/gsmap_20261125_121801_v2; G0=$N/ffsonly_ba2/b/gs/gaussians.pt; G1=runs/noise_floor_20261128/seed1/gs/gaussians.pt; set -e
$PY realism/r_v2.py score $R/v2/c08 c08=$R/c08/gs/gaussians.pt c08ctl=$R/c08ctl/gs/gaussians.pt
$PY realism/r_heldout.py $R/c08/heldout.json base_s0=$G0 base_s1=$G1 c08=$R/c08/gs/gaussians.pt c08ctl=$R/c08ctl/gs/gaussians.pt
$PY realism/r_views.py $R/c08/views $R/c08/gs/gaussians.pt

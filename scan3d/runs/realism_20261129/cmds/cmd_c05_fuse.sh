cd /home/system/scanner/StereoDepthSeg-gsmap/scan3d; source $HOME/scanner/gsplat_env/env.sh; export OMP_NUM_THREADS=8 OPENBLAS_NUM_THREADS=8 MKL_NUM_THREADS=8 PYTHONUNBUFFERED=1; PY="taskset -c 0-7 nice -n 10 $HOME/scanner/gsmap_env/venv/bin/python -W ignore"
R=runs/realism_20261129; N=runs/gsmap_20261125_121801_v2; G0=$N/ffsonly_ba2/b/gs/gaussians.pt; G1=runs/noise_floor_20261128/seed1/gs/gaussians.pt; set -e
[ -e $R/inputs/fused_moge/.done ] || { $PY realism/r_fuse_moge.py $R/inputs/fused_moge && date > $R/inputs/fused_moge/.done; }

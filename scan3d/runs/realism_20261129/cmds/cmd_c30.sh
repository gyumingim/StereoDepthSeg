cd /home/system/scanner/StereoDepthSeg-gsmap/scan3d; source $HOME/scanner/gsplat_env/env.sh; export OMP_NUM_THREADS=8 OPENBLAS_NUM_THREADS=8 MKL_NUM_THREADS=8 PYTHONUNBUFFERED=1; PY="taskset -c 0-7 nice -n 10 $HOME/scanner/gsmap_env/venv/bin/python -W ignore"
R=runs/realism_20261129; set -e
# c30 pose-residual diagnosis (GATE: $R/c30/GATE.md). Renders + per-frame camera fits only; writes $R/c30/posediag.json, summary.txt.
$PY realism/r_c30_posediag.py twin_s0=$R/twin0/gs/gaussians.pt twin_s1=$R/twin1/gs/gaussians.pt base_s0=runs/gsmap_20261125_121801_v2/ffsonly_ba2/b/gs/gaussians.pt out=$R/c30
[ -s $R/c30/posediag.json ]

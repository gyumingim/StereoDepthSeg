# 2026-12-03 c05pc full map (EXPLORATORY; seed 0, not leak-free, like c05b3r) -> viewer file, same export as gv_c05b3r (realism/r_export.py --flat), CPU only.
cd /home/system/scanner/StereoDepthSeg-gsmap/scan3d; source $HOME/scanner/gsplat_env/env.sh
export CUDA_VISIBLE_DEVICES="" OMP_NUM_THREADS=8 OPENBLAS_NUM_THREADS=8 MKL_NUM_THREADS=8 PYTHONUNBUFFERED=1
R=runs/realism_20261129; W=/mnt/c/Users/a3162/scan3d_handoff/site/walk2; set -e
[ -e $R/c05pc/gs/gaussians.pt ]
taskset -c 8-15 nice -n 19 $HOME/scanner/gsmap_env/venv/bin/python -W ignore realism/r_export.py $R/c05pc/gs/gaussians.pt --flat $W/gv_c05pc_sh3.spz
ls -la $W/gv_c05pc_sh3.spz $W/gv_c05b3r_sh3.spz

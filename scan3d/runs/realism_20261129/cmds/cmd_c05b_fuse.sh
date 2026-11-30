cd /home/system/scanner/StereoDepthSeg-gsmap/scan3d; source $HOME/scanner/gsplat_env/env.sh; export OMP_NUM_THREADS=8 OPENBLAS_NUM_THREADS=8 MKL_NUM_THREADS=8 PYTHONUNBUFFERED=1; PY="taskset -c 0-7 nice -n 10 $HOME/scanner/gsmap_env/venv/bin/python -W ignore"
R=runs/realism_20261129; set -e
[ -e $R/inputs/fused_moge_b/.done ] || { $PY realism/r_fuse_moge_b.py $R/inputs/fused_moge_b && date > $R/inputs/fused_moge_b/.done; }

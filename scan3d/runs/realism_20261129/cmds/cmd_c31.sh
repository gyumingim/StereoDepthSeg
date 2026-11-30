cd /home/system/scanner/StereoDepthSeg-gsmap/scan3d; source $HOME/scanner/gsplat_env/env.sh; export OMP_NUM_THREADS=8 OPENBLAS_NUM_THREADS=8 MKL_NUM_THREADS=8 PYTHONUNBUFFERED=1; PY="taskset -c 0-7 nice -n 10 $HOME/scanner/gsmap_env/venv/bin/python -W ignore"
R=runs/realism_20261129; set -e
# c31 viewer loss split (GATE: $R/c31/GATE.md): quantisation (decoded .spz vs trained) vs renderer (Spark capture vs decoded), base_s0, 24 GV poses
[ -e $R/c22/cap/base_s0/gv_base_s0.json ]
R_NO_ISP=1 $PY realism/r_c31_gap.py out=$R/c31
[ -e $R/c31/gap.json ]

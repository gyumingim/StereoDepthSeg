cd /home/system/scanner/StereoDepthSeg-gsmap/scan3d; source $HOME/scanner/gsplat_env/env.sh; export OMP_NUM_THREADS=8 OPENBLAS_NUM_THREADS=8 MKL_NUM_THREADS=8 PYTHONUNBUFFERED=1; PY="taskset -c 0-7 nice -n 10 $HOME/scanner/gsmap_env/venv/bin/python -W ignore"
R=runs/realism_20261129; set -e
# c33 flat-3DGS check (GATE: $R/c33/GATE.md): gsplat 3DGS (D1 classic, D2 antialiased, D3 eps2d 0) of the decoded viewer file vs Spark capture; base_s0, 24 GV poses; < 1 min GPU
[ -e $R/c31/gap.json ]
[ -e $R/c22/cap/base_s0/gv_base_s0.json ]
R_NO_ISP=1 $PY realism/r_c33_flat.py out=$R/c33
[ -e $R/c33/flat.json ]

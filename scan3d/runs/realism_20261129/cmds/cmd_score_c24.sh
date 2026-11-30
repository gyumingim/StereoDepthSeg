cd /home/system/scanner/StereoDepthSeg-gsmap/scan3d; source $HOME/scanner/gsplat_env/env.sh; export OMP_NUM_THREADS=8 OPENBLAS_NUM_THREADS=8 MKL_NUM_THREADS=8 PYTHONUNBUFFERED=1; PY="taskset -c 0-7 nice -n 10 $HOME/scanner/gsmap_env/venv/bin/python -W ignore"
R=runs/realism_20261129; set -e
A=""; for p in k10t k10b k10e k10c k10m; do for i in 0 1; do A="$A ${p}_s$i=$R/${p}$i/gs/gaussians.pt"; done; done
$PY realism/r_v2.py g2 $R/v2/c24 $A
$PY realism/r_v2.py score $R/v2/c24 k10t_s0=$R/k10t0/gs/gaussians.pt k10t_s1=$R/k10t1/gs/gaussians.pt k10m_s0=$R/k10m0/gs/gaussians.pt k10m_s1=$R/k10m1/gs/gaussians.pt
$PY realism/r_c24.py

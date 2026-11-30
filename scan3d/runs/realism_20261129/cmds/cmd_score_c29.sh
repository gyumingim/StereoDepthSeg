cd /home/system/scanner/StereoDepthSeg-gsmap/scan3d; source $HOME/scanner/gsplat_env/env.sh; export OMP_NUM_THREADS=8 OPENBLAS_NUM_THREADS=8 MKL_NUM_THREADS=8 PYTHONUNBUFFERED=1; PY="taskset -c 0-7 nice -n 10 $HOME/scanner/gsmap_env/venv/bin/python -W ignore"
R=runs/realism_20261129; T0=$R/twin0/gs/gaussians.pt; T1=$R/twin1/gs/gaussians.pt; set -e
$PY realism/r_v2.py g2 $R/v2/c29 c29_s0=$R/c29t0/gs/gaussians.pt c29_s1=$R/c29t1/gs/gaussians.pt
$PY realism/r_v2.py score $R/v2/c29 c29_s0=$R/c29t0/gs/gaussians.pt c29_s1=$R/c29t1/gs/gaussians.pt
$PY realism/r_heldout.py $R/c29t0/heldout.json twin_s0=$T0 twin_s1=$T1 c29_s0=$R/c29t0/gs/gaussians.pt c29_s1=$R/c29t1/gs/gaussians.pt
[ -e $R/v2/base/g2_noise.json ]
$PY realism/r_jt1.py c29 v2/c29 c29t0/heldout.json c29t0/verdict_c29.json

cd /home/system/scanner/StereoDepthSeg-gsmap/scan3d; source $HOME/scanner/gsplat_env/env.sh; export OMP_NUM_THREADS=8 OPENBLAS_NUM_THREADS=8 MKL_NUM_THREADS=8 PYTHONUNBUFFERED=1; PY="taskset -c 0-7 nice -n 10 $HOME/scanner/gsmap_env/venv/bin/python -W ignore"
R=runs/realism_20261129; T0=$R/twin0/gs/gaussians.pt; T1=$R/twin1/gs/gaussians.pt; set -e
$PY realism/r_v2.py g2 $R/v2/c21 c21t_s0=$R/c21t0/gs/gaussians.pt c21t_s1=$R/c21t1/gs/gaussians.pt
$PY realism/r_v2.py score $R/v2/c21 c21t_s0=$R/c21t0/gs/gaussians.pt c21t_s1=$R/c21t1/gs/gaussians.pt
$PY realism/r_heldout.py $R/c21t0/heldout.json twin_s0=$T0 twin_s1=$T1 c21t_s0=$R/c21t0/gs/gaussians.pt c21t_s1=$R/c21t1/gs/gaussians.pt
$PY realism/r_views.py $R/c21t0/views $R/c21t0/gs/gaussians.pt
$PY realism/r_views.py $R/c21t0/views_twin0 $T0
$PY realism/r_duel_side.py c21t_s0 $R/v2/c21 $R/c21t0/views $R/c21t0/duel 20261153 --ref twin_s0 --ref-v2 $R/v2/c14t --ref-views $R/c21t0/views_twin0

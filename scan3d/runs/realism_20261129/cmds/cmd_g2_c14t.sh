cd /home/system/scanner/StereoDepthSeg-gsmap/scan3d; source $HOME/scanner/gsplat_env/env.sh; export OMP_NUM_THREADS=8 OPENBLAS_NUM_THREADS=8 MKL_NUM_THREADS=8 PYTHONUNBUFFERED=1; PY="taskset -c 0-7 nice -n 10 $HOME/scanner/gsmap_env/venv/bin/python -W ignore"
R=runs/realism_20261129; N=runs/gsmap_20261125_121801_v2; G0=$N/ffsonly_ba2/b/gs/gaussians.pt; G1=runs/noise_floor_20261128/seed1/gs/gaussians.pt; set -e
$PY realism/r_v2.py g2 $R/v2/c14t c14t_s0=$R/c14t0/gs/gaussians.pt c14t_s1=$R/c14t1/gs/gaussians.pt
$PY realism/r_v2.py score $R/v2/c14t c14t_s0=$R/c14t0/gs/gaussians.pt c14t_s1=$R/c14t1/gs/gaussians.pt twin_s0=$R/twin0/gs/gaussians.pt twin_s1=$R/twin1/gs/gaussians.pt c14x0r=$R/c14x0r/gs/gaussians.pt
$PY realism/r_heldout.py $R/c14x0r/heldout.json base_s0=$G0 base_s1=$G1 c14x0=$R/c14x0/gs/gaussians.pt c14x0r=$R/c14x0r/gs/gaussians.pt

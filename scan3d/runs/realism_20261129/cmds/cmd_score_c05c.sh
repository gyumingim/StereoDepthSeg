cd /home/system/scanner/StereoDepthSeg-gsmap/scan3d; source $HOME/scanner/gsplat_env/env.sh; export OMP_NUM_THREADS=8 OPENBLAS_NUM_THREADS=8 MKL_NUM_THREADS=8 PYTHONUNBUFFERED=1; PY="taskset -c 0-7 nice -n 10 $HOME/scanner/gsmap_env/venv/bin/python -W ignore"
R=runs/realism_20261129; T0=$R/twin0/gs/gaussians.pt; T1=$R/twin1/gs/gaussians.pt; set -e
$PY realism/r_v2.py g2 $R/v2/c05c c05c_s0=$R/c05cnl0/gs/gaussians.pt c05c_s1=$R/c05cnl1/gs/gaussians.pt
$PY realism/r_v2.py score $R/v2/c05c c05c_s0=$R/c05cnl0/gs/gaussians.pt c05c_s1=$R/c05cnl1/gs/gaussians.pt
$PY realism/r_heldout.py $R/c05cnl0/heldout.json twin_s0=$T0 twin_s1=$T1 c05c_s0=$R/c05cnl0/gs/gaussians.pt c05c_s1=$R/c05cnl1/gs/gaussians.pt
[ -e $R/v2/base/g2_noise.json ]
$PY realism/r_jt1.py c05c v2/c05c c05cnl0/heldout.json c05cnl0/verdict_c05c.json

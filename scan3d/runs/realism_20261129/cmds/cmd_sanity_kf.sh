# 11-30 v4 (Fable c00 meta check): ruler sanity - G3 at training keyframe poses (floater should be ~0 there). Not a verdict ruler.
cd /home/system/scanner/StereoDepthSeg-gsmap/scan3d; source $HOME/scanner/gsplat_env/env.sh; export OMP_NUM_THREADS=8 OPENBLAS_NUM_THREADS=8 MKL_NUM_THREADS=8 PYTHONUNBUFFERED=1; PY="taskset -c 0-7 nice -n 10 $HOME/scanner/gsmap_env/venv/bin/python -W ignore"
A=runs/appear_20261129/e1; R=runs/realism_20261129; N=runs/gsmap_20261125_121801_v2
G0=$N/ffsonly_ba2/b/gs/gaussians.pt; G1=runs/noise_floor_20261128/seed1/gs/gaussians.pt
$PY realism/r_sanity_kf.py $R/v2/sanity_kf.json base_s0=$G0 base_s1=$G1 lite400k_s0=$G0:lite400000

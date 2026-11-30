cd /home/system/scanner/StereoDepthSeg-gsmap/scan3d; source $HOME/scanner/gsplat_env/env.sh; export OMP_NUM_THREADS=8 OPENBLAS_NUM_THREADS=8 MKL_NUM_THREADS=8 PYTHONUNBUFFERED=1; PY="taskset -c 0-7 nice -n 10 $HOME/scanner/gsmap_env/venv/bin/python -W ignore"
R=runs/realism_20261129; N=runs/gsmap_20261125_121801_v2; G0=$N/ffsonly_ba2/b/gs/gaussians.pt; G1=runs/noise_floor_20261128/seed1/gs/gaussians.pt; set -e
$PY realism/r_v2.py score $R/v2/c05b c05b=$R/c05b/gs/gaussians.pt
$PY realism/r_heldout.py $R/c05b/heldout.json base_s0=$G0 base_s1=$G1 c05b=$R/c05b/gs/gaussians.pt
$PY realism/r_views.py $R/c05b/views $R/c05b/gs/gaussians.pt
$PY realism/r_verdict.py c05b c05b
$PY realism/r_pose_terms.py $R/c05b/poses_186_189_190.json 186,189,190 base_s0=$R/v2/base/base_s0.json c05=$R/v2/c05/c05.json c05b=$R/v2/c05b/c05b.json
$PY realism/r_duel_side.py c05b $R/v2/c05b $R/c05b/views $R/c05b/duel 20261151

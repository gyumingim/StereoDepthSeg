cd /home/system/scanner/StereoDepthSeg-gsmap/scan3d; source $HOME/scanner/gsplat_env/env.sh; export OMP_NUM_THREADS=8 PYTHONUNBUFFERED=1; PY="taskset -c 0-7 nice -n 10 $HOME/scanner/gsmap_env/venv/bin/python -W ignore"
R=runs/realism_20261129; G0=runs/gsmap_20261125_121801_v2/ffsonly_ba2/b/gs/gaussians.pt; set -e
$PY realism/r_pose_render.py $R/c05b/worst_poses.jpg "199,104,112,102" base_s0=$G0 c05b=$R/c05b/gs/gaussians.pt

cd /home/system/scanner/StereoDepthSeg-gsmap/scan3d; source $HOME/scanner/gsplat_env/env.sh; export OMP_NUM_THREADS=8 PYTHONUNBUFFERED=1 R_NO_ISP=1; PY="taskset -c 0-7 nice -n 10 $HOME/scanner/gsmap_env/venv/bin/python -W ignore"
R=runs/realism_20261129; G1=runs/noise_floor_20261128/seed1/gs/gaussians.pt; set -e
$PY realism/r_pose_render.py $R/c05s1/worst_poses_a.jpg "199,104,102,169" base_s1=$G1 c05s1=$R/c05s1/gs/gaussians.pt
$PY realism/r_pose_render.py $R/c05s1/worst_poses_b.jpg "147,150,112" base_s1=$G1 c05s1=$R/c05s1/gs/gaussians.pt

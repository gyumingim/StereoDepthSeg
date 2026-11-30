cd /home/system/scanner/StereoDepthSeg-gsmap/scan3d; source $HOME/scanner/gsplat_env/env.sh; export OMP_NUM_THREADS=8 OPENBLAS_NUM_THREADS=8 MKL_NUM_THREADS=8 PYTHONUNBUFFERED=1; PY="taskset -c 0-7 nice -n 10 $HOME/scanner/gsmap_env/venv/bin/python -W ignore"
# ORCH v5 morning blind pick base_s0 vs c05b: 17 pairs (held photos / side poses / wall close-ups) + 120-frame off-path fly-through x 2 maps.
# Writes site/realism/morning/pair_NN.jpg, fly_A/B.mp4, site/morning_pick.html; hidden key runs/realism_20261129/morning/key.json. R_NO_ISP=1 = viewer look.
set -e; export R_NO_ISP=1
$PY realism/r_morning_pick.py render

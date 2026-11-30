cd /home/system/scanner/StereoDepthSeg-gsmap/scan3d; export OMP_NUM_THREADS=8 OPENBLAS_NUM_THREADS=8 MKL_NUM_THREADS=8 PYTHONUNBUFFERED=1
set -e
# c05c (1) leak-free twin: two-sided cleaning + hold frames never used as testers
[ -e runs/realism_20261129/inputs/fused_moge_cnl/meta.json ] && echo "exists fused_moge_cnl" || FUSE_TWOSIDED=1 FUSE_EXCLUDE=/home/system/scanner/StereoDepthSeg-gsmap/scan3d/runs/realism_20261129/ruler_v2/hold_frames.txt taskset -c 0-7 nice -n 10 $HOME/scanner/gsmap_env/venv/bin/python -W ignore realism/r_fuse_moge_b.py runs/realism_20261129/inputs/fused_moge_cnl --no-measure
# c05c (2) full map: two-sided cleaning, all keyframes as testers
[ -e runs/realism_20261129/inputs/fused_moge_c/meta.json ] && echo "exists fused_moge_c" || FUSE_TWOSIDED=1 taskset -c 0-7 nice -n 10 $HOME/scanner/gsmap_env/venv/bin/python -W ignore realism/r_fuse_moge_b.py runs/realism_20261129/inputs/fused_moge_c --no-measure

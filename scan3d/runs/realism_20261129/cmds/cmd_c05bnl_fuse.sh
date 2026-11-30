cd /home/system/scanner/StereoDepthSeg-gsmap/scan3d; export OMP_NUM_THREADS=8 OPENBLAS_NUM_THREADS=8 MKL_NUM_THREADS=8 PYTHONUNBUFFERED=1
set -e; [ -e runs/realism_20261129/inputs/fused_moge_bnl/meta.json ] && { echo exists; exit 0; }
FUSE_EXCLUDE=/home/system/scanner/StereoDepthSeg-gsmap/scan3d/runs/realism_20261129/ruler_v2/hold_frames.txt taskset -c 0-7 nice -n 10 $HOME/scanner/gsmap_env/venv/bin/python -W ignore realism/r_fuse_moge_b.py runs/realism_20261129/inputs/fused_moge_bnl --no-measure

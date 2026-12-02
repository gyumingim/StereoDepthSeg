cd /home/system/scanner/StereoDepthSeg-gsmap/scan3d; export OMP_NUM_THREADS=8 OPENBLAS_NUM_THREADS=8 MKL_NUM_THREADS=8 PYTHONUNBUFFERED=1
# 2026-12-02 c05b3r: copy of cmd_c05b3nl_fuse.sh (+ full-map input like fused_moge3b_vitg) with ONLY the FFS source swapped:
# FUSE_FFS_DIR = ffsonly_ba3/fused (all FFS rebuilt on the final BA2 poses, gsmap/gsm_ffs_ba3.py). MoGe-3 vitg unchanged.
# fused_moge3brnl3 = leak-free (FUSE_EXCLUDE hold frames), fused_moge3br_vitg = full-map input with the violation measurement.
set -e; R=runs/realism_20261129; F3=/home/system/scanner/StereoDepthSeg-gsmap/scan3d/runs/gsmap_20261125_121801_v2/ffsonly_ba3/fused
[ -e $F3/info.json ]
PY="taskset -c 0-7 nice -n 10 $HOME/scanner/gsmap_env/venv/bin/python -W ignore realism/r_fuse_moge_b.py"
[ -e $R/inputs/fused_moge3brnl3/meta.json ] || FUSE_FFS_DIR=$F3 FUSE_MOGE_DIR=/home/system/scanner/StereoDepthSeg-gsmap/scan3d/runs/realism_20261129/inputs/depth_moge3_vitg FUSE_EXCLUDE=/home/system/scanner/StereoDepthSeg-gsmap/scan3d/runs/realism_20261129/ruler_v3/hold_frames.txt $PY $R/inputs/fused_moge3brnl3 --no-measure
[ -e $R/inputs/fused_moge3br_vitg/meta.json ] || FUSE_FFS_DIR=$F3 FUSE_MOGE_DIR=/home/system/scanner/StereoDepthSeg-gsmap/scan3d/runs/realism_20261129/inputs/depth_moge3_vitg $PY $R/inputs/fused_moge3br_vitg

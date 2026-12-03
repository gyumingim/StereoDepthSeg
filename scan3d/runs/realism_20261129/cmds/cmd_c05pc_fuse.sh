cd /home/system/scanner/StereoDepthSeg-gsmap/scan3d; export OMP_NUM_THREADS=8 OPENBLAS_NUM_THREADS=8 MKL_NUM_THREADS=8 PYTHONUNBUFFERED=1
# 2026-12-03 c05pc (EXPLORATORY): copy of cmd_c05m2_fuse.sh with ONLY the AI depth swapped (FUSE_MOGE_DIR = PromptDA-L prompted by conditioned MapAnything).
# fused_pdanl = leak-free (FUSE_EXCLUDE hold frames as testers AND depth_pda_condnl comes from depth_mapany_condnl, hold frames never MapAnything inputs).
# fused_pda   = full-map input (all frames), with the violation measurement.
set -e; R=runs/realism_20261129; F3=/home/system/scanner/StereoDepthSeg-gsmap/scan3d/runs/gsmap_20261125_121801_v2/ffsonly_ba3/fused
[ -e $F3/info.json ]
PY="taskset -c 0-7 nice -n 10 $HOME/scanner/gsmap_env/venv/bin/python -W ignore realism/r_fuse_moge_b.py"
[ -e $R/inputs/fused_pdanl/meta.json ] || FUSE_FFS_DIR=$F3 FUSE_MOGE_DIR=/home/system/scanner/StereoDepthSeg-gsmap/scan3d/runs/realism_20261129/inputs/depth_pda_condnl FUSE_EXCLUDE=/home/system/scanner/StereoDepthSeg-gsmap/scan3d/runs/realism_20261129/ruler_v3/hold_frames.txt $PY $R/inputs/fused_pdanl --no-measure
[ -e $R/inputs/fused_pda/meta.json ] || FUSE_FFS_DIR=$F3 FUSE_MOGE_DIR=/home/system/scanner/StereoDepthSeg-gsmap/scan3d/runs/realism_20261129/inputs/depth_pda_cond $PY $R/inputs/fused_pda

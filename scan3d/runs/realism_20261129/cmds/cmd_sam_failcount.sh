#!/bin/bash
# 2026-12-03 SAM-as-ruler (Fable item 1): render -> SAM 3.1 -> count. Read-only reading, no training. One GPU job at a time (sequential).
cd /home/system/scanner/StereoDepthSeg-gsmap/scan3d; source $HOME/scanner/gsplat_env/env.sh
export OMP_NUM_THREADS=8 OPENBLAS_NUM_THREADS=8 MKL_NUM_THREADS=8 PYTHONUNBUFFERED=1 HF_HUB_OFFLINE=1 TRANSFORMERS_OFFLINE=1
set -e
O=runs/realism_20261129/sam_failcount; mkdir -p $O
PY="nice -n 10 $HOME/scanner/gsmap_env/venv/bin/python -W ignore"
SPY="nice -n 10 $HOME/scanner/sam3_venv/bin/python -W ignore"
nvidia-smi --query-compute-apps=pid,process_name --format=csv
[ "$1" = "count" ] || { [ -e $O/rgb/c05b3rnl_s0/199.png ] || $PY realism/r_sam_failcount.py render $O; }
[ "$1" = "count" ] || (cd ~/scanner/sam3_src && $SPY /home/system/scanner/StereoDepthSeg-gsmap/scan3d/realism/r_sam_failcount.py sam /home/system/scanner/StereoDepthSeg-gsmap/scan3d/$O)
$PY realism/r_sam_failcount.py count $O
echo ALLDONE

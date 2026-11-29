#!/bin/bash
# GPU job alone (no CPU-heavy work alongside), nice 10, 8 cores; GPU power limit untouched.
cd ~/scanner/compo_env/TRELLIS
export PYTHONPATH=/home/system/scanner/compo_env/stubs:/home/system/scanner/compo_env/TRELLIS ATTN_BACKEND=sdpa XFORMERS_DISABLED=1 SPARSE_ATTN_BACKEND=xformers SPCONV_ALGO=native OMP_NUM_THREADS=8
log=~/scanner/StereoDepthSeg-gsmap/scan3d/runs/compo2_20261129/logs/m3_trellis.log
nice -n 10 taskset -c 0-7 ~/scanner/compo_env/trellis_venv/bin/python ~/scanner/StereoDepthSeg-gsmap/scan3d/compo2/m3_trellis.py > $log 2>&1
echo "exit $?" >> $log
grep -v "it/s\|s/it\|Sampling" $log | tail -30

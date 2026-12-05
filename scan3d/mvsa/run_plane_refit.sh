#!/bin/bash
# mvsa plane_v1 step 1: room1 per-SAM-segment planes + surface grouping re-run with cross-view-checked MVSA depth (depth_all_chk F == 1)
# instead of FFS (r1_common R1_DEPTH / R1_OUT overrides; method unchanged).  CPU.
#   run_plane_refit.sh NAME [ANG_deg OFF_m]   (default 3 deg / 0.03 m = room1 values; NAME=room1 -> plane_v1/room1)
cd ~/scanner/StereoDepthSeg-gsmap/scan3d/room1
N=${1:-room1}; P=$PWD/../runs/mvsa_20261205/plane_v1/$N; mkdir -p $P
export R1_OUT=$P R1_DEPTH=$PWD/../runs/mvsa_20261205/depth_all_chk OMP_NUM_THREADS=8 PYTHONUNBUFFERED=1
[ -n "$2" ] && export R1_ANG=$2 R1_OFF=$3
if [ ! -f $P/segs.npz ]; then
  ./py.sh r1_segs.py > $P/segs.log 2>&1 || { echo segs FAILED; exit 1; }
fi
./py.sh r1_shell.py > $P/shell.log 2>&1 || { echo shell FAILED; tail $P/shell.log; exit 1; }
grep -m1 "group:" $P/shell.log; tail -1 $P/shell.log | cut -c1-600

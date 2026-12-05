#!/bin/bash
# surface_20261205 helper: wait up to $2 seconds for regex $1 in file $3, then print a status line set
end=$(( $(date +%s) + $2 ))
while [ $(date +%s) -lt $end ]; do grep -q "$1" "$3" 2>/dev/null && break; sleep 20; done
R=/home/system/scanner/StereoDepthSeg-gsmap/scan3d/runs/surface_20261205
date; tail -c 140 $R/pgsr/full/train.log; echo; cat $R/pgsr/full/post.log 2>/dev/null; cat $R/orch1.log 2>/dev/null; tail -2 $R/monosdf/train_runs.log 2>/dev/null

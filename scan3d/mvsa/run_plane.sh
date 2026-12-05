#!/bin/bash
# mvsa plane_v1 chain (CPU): p_snap (all kf) -> m_metrics (30 test kf; FFS, MOGE, MVSA raw = depth_all, MVSAP = plane_v1/depth_pe)
#   run_plane.sh [snap|met|all]   log: runs/mvsa_20261205/plane_v1/chain.log
cd ~/scanner/StereoDepthSeg-gsmap/scan3d/mvsa
R=$PWD/../runs/mvsa_20261205; P=$R/plane_v1; mkdir -p $P
PY="nice -n 10 $HOME/scanner/gsmap_env/venv/bin/python -W ignore"; export OMP_NUM_THREADS=8 PYTHONUNBUFFERED=1
log() { echo "$(date '+%F %T') $*" >> $P/chain.log; }
W=${1:-all}
if [ $W = snap -o $W = all ]; then
  $PY p_snap.py $P/depth_pe > $P/snap.log 2>&1 || { log "snap FAILED"; exit 1; }; log "snap done"
fi
if [ $W = met -o $W = all ]; then
  mkdir -p $P/met; $PY m_metrics.py $P/met $R/depth_all MVSAP=$P/depth_pe > $P/met/metrics.log 2>&1 || { log "metrics FAILED"; exit 1; }; log "metrics done"
fi

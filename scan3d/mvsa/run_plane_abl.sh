#!/bin/bash
# mvsa plane_v1 ablation (CPU): p_snap on the 30 metric test kf + kf-order neighbours +-2 with (a) snap only, (b) snap + edges (no cross-view
# drop); then m_metrics with all variants (full = plane_v1/depth_pe).  out: plane_v1/abl_*/, plane_v1/met_abl/
cd ~/scanner/StereoDepthSeg-gsmap/scan3d/mvsa
R=$PWD/../runs/mvsa_20261205; P=$R/plane_v1; PY="nice -n 10 $HOME/scanner/gsmap_env/venv/bin/python -W ignore"; export OMP_NUM_THREADS=4 PYTHONUNBUFFERED=1
IDS=$($PY -c "
import sys; sys.path.insert(0,'.')
from m_common import cams; from m_run_mvsa import test_set
kf=cams()[0]; pos={int(i):n for n,i in enumerate(kf)}; s=set()
for i in test_set(kf):
    for d in range(-2,3):
        c=pos[i]+d
        if 0<=c<len(kf): s.add(int(kf[c]))
print(','.join(map(str,sorted(s))))")
P_NOEDGE=1 P_NOXV=1 $PY p_snap.py $P/abl_snap $IDS > $P/abl_snap.log 2>&1 || exit 1
P_NOXV=1 $PY p_snap.py $P/abl_snapedge $IDS > $P/abl_snapedge.log 2>&1 || exit 1
mkdir -p $P/met_abl; $PY m_metrics.py $P/met_abl $R/depth_all SNAP=$P/abl_snap SNAPEDGE=$P/abl_snapedge MVSAP=$P/depth_pe > $P/met_abl/metrics.log 2>&1 || exit 1
tail -6 $P/met_abl/metrics.log | cut -c1-900

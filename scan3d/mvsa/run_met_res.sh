#!/bin/bash
cd ~/scanner/StereoDepthSeg-gsmap/scan3d/mvsa
R=../runs/mvsa_20261205
for r in pad 768; do
  mkdir -p $R/res_$r
  nice -n 10 ~/scanner/gsmap_env/venv/bin/python -W ignore m_metrics.py $R/res_$r $R/test_$r > $R/res_$r/metrics.log 2>&1
  echo "== $r"; tail -4 $R/res_$r/metrics.log | cut -c1-900
done

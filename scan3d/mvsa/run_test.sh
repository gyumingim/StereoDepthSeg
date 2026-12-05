#!/bin/bash
cd ~/scanner/StereoDepthSeg-gsmap/scan3d/mvsa
for r in pad 768; do
  nice -n 10 ~/scanner/mvsa_env/bin/python -W ignore m_run_mvsa.py ../runs/mvsa_20261205/test_$r test --res $r > ../runs/mvsa_20261205/test_$r.log 2>&1
  tail -1 ../runs/mvsa_20261205/test_$r.log | cut -c1-700
done

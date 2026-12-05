#!/bin/bash
cd ~/scanner/StereoDepthSeg-gsmap/scan3d/mvsa
R=../runs/mvsa_20261205
nice -n 10 ~/scanner/gsmap_env/venv/bin/python -W ignore m_metrics.py $R $R/test_pad $R/test_da3 > $R/metrics.log 2>&1
tail -4 $R/metrics.log | cut -c1-1200
nice -n 10 ~/scanner/gsmap_env/venv/bin/python -W ignore m_figs.py $R $R/test_pad $R/test_da3 2>&1 | tail -8

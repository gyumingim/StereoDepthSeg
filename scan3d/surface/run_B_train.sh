#!/bin/bash
# surface_20261205 task B: PGSR training on our 121801 scene (s_pgsr_data.py), patched trainer train_sf.py (s_pgsr_patch.py).
#   bash run_B_train.sh OUT_NAME ITERS [extra PGSR args]
# Settings: PGSR defaults (multi-view NCC 0.15 + geometric 0.03 from iter 7000, single-view normal 0.015) + README advice for weakly textured
# indoor scenes (--max_abs_split_points 0, --opacity_cull_threshold 0.05) + PGSR's own exposure compensation + images kept on CPU
# + priors: photo-loss mask, MVSA plane-v2 depth (w 0.05 rel. L1) and MoGe-2 normals (w 0.025, 1 - cos), both decayed linearly to 20 %.
cd ~/scanner/pgsr_env/src
R=/home/system/scanner/StereoDepthSeg-gsmap/scan3d/runs/surface_20261205/pgsr; D=$R/data; O=$R/$1; IT=$2; shift 2
source $HOME/scanner/gsplat_env/env.sh
export PYTHONPATH=$HOME/scanner/pgsr_env/shim PYTHONUNBUFFERED=1
mkdir -p $O
echo "$(date '+%F %T') start $O iters $IT args $*" >> $R/train_runs.log
nice -n 10 ../venv/bin/python -W ignore train_sf.py -s $D -m $O --iterations $IT --data_device cpu --max_abs_split_points 0 --opacity_cull_threshold 0.05 \
  --exposure_compensation --prior_dir $D/priors --depth_prior_w 0.05 --normal_prior_w 0.025 --test_iterations -1 --save_iterations $IT --quiet "$@" > $O/train.log 2>&1
echo "$(date '+%F %T') end $O rc $?" >> $R/train_runs.log

#!/bin/bash
# c45 bake: gsm_texture3 with the exact args of the old ffsonly2 bake (run_ffs_relax.sh tex step: gsm_texture2 + gsm_atlas8k = --cap 8192)
# usage: bake.sh MESH OUT.glb
cd ~/scanner/StereoDepthSeg-gsmap
N=$PWD/scan3d/runs/gsmap_20261125_121801_v2
export OMP_NUM_THREADS=8 OPENBLAS_NUM_THREADS=8 MKL_NUM_THREADS=8 CUDA_VISIBLE_DEVICES= GSMAP_RUN=$N/ffsonly_ba2/evalrun_newcams2
exec taskset -c 8-15 nice -n 10 $HOME/scanner/gsmap_env/venv/bin/python scan3d/gsmap/gsm_texture3.py --dump $N/ba_partners2/run/dump_ba --rec $N/rec --gt lensonly   --chunk 0.75 --fill-all 1 --drop-views 0 --no-gain 1 --cap 8192 "$1" "$2"

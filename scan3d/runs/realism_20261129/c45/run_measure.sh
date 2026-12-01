#!/bin/bash
cd ~/scanner/StereoDepthSeg-gsmap/scan3d
export OMP_NUM_THREADS=8 OPENBLAS_NUM_THREADS=8 MKL_NUM_THREADS=8 CUDA_VISIBLE_DEVICES=
taskset -c 8-15 nice -n 10 $HOME/scanner/gsmap_env/venv/bin/python realism/r_c45_planar.py measure && taskset -c 8-15 nice -n 10 $HOME/scanner/gsmap_env/venv/bin/python realism/r_c45_planar.py duel
echo EXIT $?

#!/bin/bash
# usage: run.sh TAG [s3d_run args...]
export PATH=/home/system/scanner/sam3d_env/bin:/usr/local/bin:/usr/bin:/bin:/usr/lib/wsl/lib
export HF_HUB_OFFLINE=1
export CUDA_HOME=/home/system/scanner/gsplat_env/cuda128
export TORCH_EXTENSIONS_DIR=/home/system/scanner/sam3d_work/torch_ext
export TORCH_CUDA_ARCH_LIST=12.0
export MAX_JOBS=8
NV=/home/system/scanner/sam3d_env/lib/python3.11/site-packages/nvidia
export CPATH=$CUDA_HOME/targets/x86_64-linux/include:$NV/cublas/include:$NV/cusparse/include:$NV/cusolver/include:$NV/curand/include:$NV/cuda_runtime/include
TAG=$1; shift
cd /home/system/scanner/sam3d_work
nice -n 10 python /home/system/scanner/StereoDepthSeg-gsmap/scan3d/sam3d/s3d_run.py \
  --boxes /home/system/scanner/sam3d_work/boxes.json --pm_dir /home/system/scanner/sam3d_work/pointmaps \
  --out /home/system/scanner/sam3d_work/out_$TAG "$@" > /home/system/scanner/sam3d_work/log_$TAG.txt 2>&1
echo "EXIT $?" >> /home/system/scanner/sam3d_work/log_$TAG.txt

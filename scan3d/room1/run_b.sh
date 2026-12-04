#!/bin/bash
# room1 phase B GPU chain (one GPU job at a time, nice 10): MoGe-2 pointmaps for the best views -> scale to FFS -> SAM 3D Objects
# (staged-GPU 16 GB method of scan3d/sam3d/s3d_run.py, unchanged; textured GLB + gaussian PLY). Log: runs/room1_20261204/b_*.log
set -u
S=/home/system/scanner/StereoDepthSeg-gsmap/scan3d; O=$S/runs/room1_20261204; IMG=$S/runs/gsmap_20261125_121801_v2/ba_partners2/run/dump_ba/img
export HF_HUB_OFFLINE=1
if [ "${SKIP_PM:-0}" != 1 ]; then
  cd $S/sam3d && nice -n 10 /home/system/scanner/moge3_venv/bin/python s3d_pointmap.py $O/s3d_boxes.json $IMG $O/pm_raw > $O/b_pointmap.log 2>&1 || { echo "pointmap failed"; exit 1; }
  $S/room1/py.sh r1_pm_scale.py $O/pm_raw $O/pm > $O/b_pmscale.log 2>&1 || { echo "pm scale failed"; exit 1; }
fi
export PATH=/home/system/scanner/sam3d_env/bin:/usr/local/bin:/usr/bin:/bin:/usr/lib/wsl/lib
export CUDA_HOME=/home/system/scanner/gsplat_env/cuda128
export TORCH_EXTENSIONS_DIR=/home/system/scanner/sam3d_work/torch_ext
export TORCH_CUDA_ARCH_LIST=12.0 MAX_JOBS=8
NV=/home/system/scanner/sam3d_env/lib/python3.11/site-packages/nvidia
export CPATH=$CUDA_HOME/targets/x86_64-linux/include:$NV/cublas/include:$NV/cusparse/include:$NV/cusolver/include:$NV/curand/include:$NV/cuda_runtime/include
cd /home/system/scanner/sam3d_work
nice -n 10 python $S/sam3d/s3d_run.py --boxes $O/s3d_boxes.json --pm_dir $O/pm --mask_dir $S/runs/realism_20261129/c05pl/sam_furn \
  --out $O/s3d_out --formats gaussian,mesh --texture ${ONLY:+--only $ONLY} > $O/b_s3d${ONLY:+_test}.log 2>&1
echo "EXIT $?" >> $O/b_s3d${ONLY:+_test}.log

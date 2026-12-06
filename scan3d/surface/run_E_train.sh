#!/bin/bash
# surface_20261205 MonoSDF v2 (floor fix) training: like run_C_train.sh but conf monosdf_v2_grids.conf (metric depth loss) and its own
# folder runs/surface_20261205/monosdf_v2 (v1 data folder reused read-only).   bash run_E_train.sh EXPNAME MAX_TOTAL_ITERS [LOGTAG]
cd ~/scanner/monosdf_env/src/code
SF=/home/system/scanner/StereoDepthSeg-gsmap/scan3d/surface; R=/home/system/scanner/StereoDepthSeg-gsmap/scan3d/runs/surface_20261205/monosdf_v2; mkdir -p $R/exps
sed "s/MAXIT/$2/; s/expname = EXPNAME/expname = $1/" $SF/monosdf_v2_grids.conf > $R/$1.conf
source $HOME/scanner/gsplat_env/env.sh
export TORCH_CUDA_ARCH_LIST=12.0 PYTHONUNBUFFERED=1 OMP_NUM_THREADS=4 PYTHONPATH=$SF${PYTHONPATH:+:$PYTHONPATH}
T=${3:-$1}
echo "$(date '+%F %T') start $T iters $2" >> $R/train_runs.log
nice -n 10 ../../venv/bin/python -W ignore -m torch.distributed.run --nproc_per_node 1 --master_port 29532 training/exp_runner.py --local_rank 0 \
  --conf $R/$1.conf --exps_folder $R/exps --cancel_vis > $R/$1.log 2>&1
rc=$?
echo "$(date '+%F %T') end $T rc $rc" >> $R/train_runs.log

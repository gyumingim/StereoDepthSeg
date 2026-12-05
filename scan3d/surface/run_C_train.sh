#!/bin/bash
# surface_20261205 task C: MonoSDF (grids) training, single GPU through torch.distributed.run (upstream runner needs a process group).
#   bash run_C_train.sh EXPNAME MAX_TOTAL_ITERS
cd ~/scanner/monosdf_env/src/code
R=/home/system/scanner/StereoDepthSeg-gsmap/scan3d/runs/surface_20261205/monosdf; mkdir -p $R/exps
sed "s/MAXIT/$2/; s/expname = ours_grids/expname = $1/" /home/system/scanner/StereoDepthSeg-gsmap/scan3d/surface/monosdf_ours_grids.conf > $R/$1.conf
source $HOME/scanner/gsplat_env/env.sh
export TORCH_CUDA_ARCH_LIST=12.0 PYTHONUNBUFFERED=1 OMP_NUM_THREADS=4
echo "$(date '+%F %T') start $1 iters $2" >> $R/train_runs.log
nice -n 10 ../../venv/bin/python -W ignore -m torch.distributed.run --nproc_per_node 1 --master_port 29531 training/exp_runner.py --local_rank 0 \
  --conf $R/$1.conf --exps_folder $R/exps --cancel_vis > $R/$1.log 2>&1
echo "$(date '+%F %T') end $1 rc $?" >> $R/train_runs.log

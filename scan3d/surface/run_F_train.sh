#!/bin/bash
# surface_20261205 MonoSDF v3 (no plane snap, no normals) training = run_E_train.sh with conf monosdf_v3_grids.conf and folder runs/surface_20261205/monosdf_v3
# (data: monosdf_v3/data, s_monosdf_data_v3.py).   bash run_F_train.sh EXPNAME MAX_TOTAL_ITERS [LOGTAG] [resume]
# resume: 4th arg "resume" -> --is_continue (latest timestamp, latest checkpoint; checkpoints every 20 epochs).
cd ~/scanner/monosdf_env/src/code
SF=/home/system/scanner/StereoDepthSeg-gsmap/scan3d/surface; R=/home/system/scanner/StereoDepthSeg-gsmap/scan3d/runs/surface_20261205/monosdf_v3; mkdir -p $R/exps
sed "s/MAXIT/$2/; s/expname = EXPNAME/expname = $1/" $SF/monosdf_v3_grids.conf > $R/$1.conf
source $HOME/scanner/gsplat_env/env.sh
export TORCH_CUDA_ARCH_LIST=12.0 PYTHONUNBUFFERED=1 OMP_NUM_THREADS=4 PYTHONPATH=$SF${PYTHONPATH:+:$PYTHONPATH}
T=${3:-$1}; CONT=""; LG=$R/$1.log
[ "$4" = "resume" ] && { CONT="--is_continue"; LG=$R/$1_resume_$(date +%H%M).log; }
echo "$(date '+%F %T') start $T iters $2 $CONT" >> $R/train_runs.log
nice -n 10 ../../venv/bin/python -W ignore -m torch.distributed.run --nproc_per_node 1 --master_port 29533 training/exp_runner.py --local_rank 0 \
  --conf $R/$1.conf --exps_folder $R/exps --cancel_vis $CONT > $LG 2>&1
rc=$?
echo "$(date '+%F %T') end $T rc $rc" >> $R/train_runs.log

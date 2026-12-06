#!/bin/bash
# surface_20261205 MonoSDF ablation training = run_F_train.sh for an ablation arm folder runs/surface_20261205/monosdf_ARM (data in ARM/data/scan1).
# Conf = monosdf_v2_grids.conf with data_dir -> ARM data and, if NW = 0, normal_l1_weight = normal_cos_weight = 0 (else v2's 0.05 + 0.05 kept).
#   bash run_G_train.sh ARM NW EXPNAME MAX_TOTAL_ITERS [resume]
# resume: 5th arg "resume" -> --is_continue (latest timestamp, latest checkpoint; checkpoints every 20 epochs).
ARM=$1; NW=$2; EXP=$3; MAXIT=$4
cd ~/scanner/monosdf_env/src/code
SF=/home/system/scanner/StereoDepthSeg-gsmap/scan3d/surface; R=/home/system/scanner/StereoDepthSeg-gsmap/scan3d/runs/surface_20261205/monosdf_$ARM; mkdir -p $R/exps
SED="s/MAXIT/$MAXIT/; s/expname = EXPNAME/expname = $EXP/; s#data_dir = .*#data_dir = $R/data#"
[ "$NW" = "0" ] && SED="$SED; s/normal_l1_weight = .*/normal_l1_weight = 0.0/; s/normal_cos_weight = .*/normal_cos_weight = 0.0/"
sed "$SED" $SF/monosdf_v2_grids.conf > $R/$EXP.conf
sed -i "1i # ablation arm $ARM (run_G_train.sh, NW=$NW): monosdf_v2_grids.conf with data_dir / normal weights replaced as below" $R/$EXP.conf
source $HOME/scanner/gsplat_env/env.sh
export TORCH_CUDA_ARCH_LIST=12.0 PYTHONUNBUFFERED=1 OMP_NUM_THREADS=4 PYTHONPATH=$SF${PYTHONPATH:+:$PYTHONPATH}
CONT=""; LG=$R/$EXP.log
[ "$5" = "resume" ] && { CONT="--is_continue"; LG=$R/${EXP}_resume_$(date +%H%M).log; }
echo "$(date '+%F %T') start $EXP iters $MAXIT $CONT" >> $R/train_runs.log
nice -n 10 ../../venv/bin/python -W ignore -m torch.distributed.run --nproc_per_node 1 --master_port 29541 training/exp_runner.py --local_rank 0 \
  --conf $R/$EXP.conf --exps_folder $R/exps --cancel_vis $CONT > $LG 2>&1
rc=$?
echo "$(date '+%F %T') end $EXP rc $rc" >> $R/train_runs.log
exit $rc

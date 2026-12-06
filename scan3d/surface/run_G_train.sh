#!/bin/bash
# surface_20261205 MonoSDF ablation training = run_F_train.sh for an ablation arm folder runs/surface_20261205/monosdf_ARM (data in ARM/data/scan1).
# Conf = monosdf_v2_grids.conf with data_dir -> ARM data and, if NW = 0, normal_l1_weight = normal_cos_weight = 0 (else v2's 0.05 + 0.05 kept).
#   bash run_G_train.sh ARM NW EXPNAME MAX_TOTAL_ITERS [resume]
# resume: 5th arg "resume" -> --is_continue (latest timestamp, latest checkpoint; checkpoints every 20 epochs).
# Collapse guard (v3 smoke 12-06: without normals the SDF lost every surface from step 500: depth_l1_m and n_l1 exactly 0, rgb ~0.22):
#   3 consecutive v2loss lines with depth_l1_m 0.0000 -> kill, move that run's timestamp folder to exps/_collapsed/, restart from FRESH
#   weights (MonoSDF sets no seed -> new random init), up to 3 restarts; noted in ARM/train_runs.log and ablation/chain.log.
ARM=$1; NW=$2; EXP=$3; MAXIT=$4
cd ~/scanner/monosdf_env/src/code
SF=/home/system/scanner/StereoDepthSeg-gsmap/scan3d/surface; R=/home/system/scanner/StereoDepthSeg-gsmap/scan3d/runs/surface_20261205/monosdf_$ARM; mkdir -p $R/exps
CL=/home/system/scanner/StereoDepthSeg-gsmap/scan3d/runs/surface_20261205/ablation/chain.log
SED="s/MAXIT/$MAXIT/; s/expname = EXPNAME/expname = $EXP/; s#data_dir = .*#data_dir = $R/data#"
[ "$NW" = "0" ] && SED="$SED; s/normal_l1_weight = .*/normal_l1_weight = 0.0/; s/normal_cos_weight = .*/normal_cos_weight = 0.0/"
sed "$SED" $SF/monosdf_v2_grids.conf > $R/$EXP.conf
sed -i "1i # ablation arm $ARM (run_G_train.sh, NW=$NW): monosdf_v2_grids.conf with data_dir / normal weights replaced as below" $R/$EXP.conf
source $HOME/scanner/gsplat_env/env.sh
export TORCH_CUDA_ARCH_LIST=12.0 PYTHONUNBUFFERED=1 OMP_NUM_THREADS=4 PYTHONPATH=$SF${PYTHONPATH:+:$PYTHONPATH}
MODE=$5; restarts=0
while true; do
  CONT=""; LG=$R/$EXP.log
  [ "$MODE" = "resume" ] && { CONT="--is_continue"; LG=$R/${EXP}_resume_$(date +%H%M).log; }
  [ "$MODE" = "fresh_restart" ] && LG=$R/${EXP}_restart${restarts}_$(date +%H%M).log
  echo "$(date '+%F %T') start $EXP iters $MAXIT $CONT ${MODE:+($MODE)}" >> $R/train_runs.log
  BEFORE=$(ls $R/exps/${EXP}_1 2>/dev/null)
  setsid nice -n 10 ../../venv/bin/python -W ignore -m torch.distributed.run --nproc_per_node 1 --master_port 29541 training/exp_runner.py --local_rank 0 \
    --conf $R/$EXP.conf --exps_folder $R/exps --cancel_vis $CONT > $LG 2>&1 &
  PID=$!; collapsed=0
  while kill -0 $PID 2>/dev/null; do
    sleep 30
    if [ $(grep -c "v2loss step" $LG) -ge 3 ] && [ $(grep "v2loss step" $LG | tail -3 | grep -c "depth_l1_m 0.0000 ") -eq 3 ]; then
      collapsed=1; kill -TERM -- -$PID 2>/dev/null; sleep 20; kill -KILL -- -$PID 2>/dev/null; break
    fi
  done
  wait $PID; rc=$?
  if [ $collapsed = 1 ]; then
    NEW=$(comm -13 <(echo "$BEFORE" | sort) <(ls $R/exps/${EXP}_1 | sort)); mkdir -p $R/exps/_collapsed
    for t in $NEW; do mv $R/exps/${EXP}_1/$t $R/exps/_collapsed/; done
    restarts=$((restarts + 1))
    MSG="COLLAPSE $ARM: 3 log lines depth_l1_m 0.0000 ($(grep 'v2loss step' $LG | tail -1 | cut -c1-120)); run moved to exps/_collapsed/$NEW; restart $restarts from fresh weights"
    echo "$(date '+%F %T') $MSG" >> $R/train_runs.log; echo "$(date '+%F %T') $MSG" >> $CL
    [ $restarts -gt 3 ] && { echo "$(date '+%F %T') end $EXP rc 9 (collapsed 4x)" >> $R/train_runs.log; exit 9; }
    MODE=fresh_restart; continue
  fi
  break
done
echo "$(date '+%F %T') end $EXP rc $rc" >> $R/train_runs.log
exit $rc

#!/bin/bash
# realism_20261129 one cycle: train a display splat = baseline ffsonly2 args (ffsonly_ba2/b/gs summary.json) + the cycle's override args
# (argparse: last value wins), then the fixed ruler (r_heldout vs base_s0/base_s1, r_views 12-view gallery), then the Spark export.
# Step-level checkpoint: $C/logs/<step>.done is skipped. GPU alone (waits for other GPU / heavy python), nice 10, cores 0-7, <= 8 threads.
# usage: run_c.sh CNN "override args" [step ...]      steps: train heldout views export
cd "$HOME/scanner/StereoDepthSeg-gsmap/scan3d"
CN=$1; OV=$2; shift 2
N=$PWD/runs/gsmap_20261125_121801_v2; R=$PWD/runs/realism_20261129; C=$R/$CN; mkdir -p $C/logs
G0=$N/ffsonly_ba2/b/gs/gaussians.pt; G1=$PWD/runs/noise_floor_20261128/seed1/gs/gaussians.pt
export OMP_NUM_THREADS=8 OPENBLAS_NUM_THREADS=8 MKL_NUM_THREADS=8 NUMEXPR_NUM_THREADS=8 PYTHONUNBUFFERED=1
PY="taskset -c 0-7 nice -n 10 $HOME/scanner/gsmap_env/venv/bin/python -W ignore"
BASE="$N/ba_partners2/run/dump_ba --fused $N/ffsonly_ba2/fused --steps 30000 --seed 0 --depth-w 0.1 --fill-w 0.1 --depth-sigma fused --hold 0 \
 --stride 3 --voxel 0.025 --max-gs 2500000 --aniso-max 5 --aniso-w 1.0 --gs-per-m2 200000 --exposure 1 --surfel 1 --max-scale 0.05 --mask-border 1"
log() { echo "$(date '+%F %T') $CN $*" >> $R/run.log; }
wait_free() {
  while true; do
    g=$(nvidia-smi --query-compute-apps=pid --format=csv,noheader 2>/dev/null | grep -c .)
    p=$(pgrep -af python | grep -E 'gsm_[a-z0-9_]+\.py|train|ffs[a-z0-9_]*\.py|kf_ba|plane_diag|appear/a[0-9]|a[0-9]_[a-z0-9]+\.py|realism/r_' | grep -c .)
    [ "$g" = 0 ] && [ "$p" = 0 ] && return
    sleep 30
  done
}
run_step() {
  local st=$1; shift
  [ -e $C/logs/$st.done ] && { log "SKIP $st (done)"; return 0; }
  for try in 1 2; do
    wait_free; log "START $st try $try"
    "$@" >> $C/logs/$st.log 2>&1; rc=$?
    log "END $st rc $rc"
    [ $rc = 0 ] && { date '+%F %T' > $C/logs/$st.done; return 0; }
  done
  log "STOP: $st failed twice"; exit 1
}
steps="$*"; [ -z "$steps" ] && steps="train heldout views export"
source $HOME/scanner/gsplat_env/env.sh
for st in $steps; do
  case $st in
    train) # no rm: gsm_train resumes from $C/gs/ckpt.pt after a power loss
           echo "$BASE $OV" > $C/train_args.txt
           run_step train $PY gsmap/gsm_train.py $BASE --out $C/gs --ckpt-every 2500 $OV ;;
    heldout) run_step heldout $PY realism/r_heldout.py $C/heldout.json base_s0=$G0 base_s1=$G1 $CN=$C/gs/gaussians.pt ;;
    views) run_step views $PY realism/r_views.py $C/views $C/gs/gaussians.pt ;;
    export) run_step export $PY realism/r_export.py $C/gs/gaussians.pt /mnt/c/Users/a3162/scan3d_handoff/site/walk2/$CN ;;
  esac
done
log "DONE $steps"

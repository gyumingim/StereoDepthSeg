#!/bin/bash
# gsmap 2026-12-02: rebuild all FFS depth with the final BA2 poses (gsm_ffs_ba3.py) -> ffsonly_ba3/ (new folder only).
# usage: run_ffs_ba3.sh step [step ...]. One heavy job at a time (wait for no GPU compute process / heavy python), nice 10, 8 cores.
cd "$HOME/scanner/StereoDepthSeg-gsmap"
N=$PWD/scan3d/runs/gsmap_20261125_121801_v2; O=$N/ffsonly_ba3; mkdir -p $O/logs
export OMP_NUM_THREADS=8 OPENBLAS_NUM_THREADS=8 MKL_NUM_THREADS=8 NUMEXPR_NUM_THREADS=8 PYTHONUNBUFFERED=1
GS="taskset -c 0-7 nice -n 10 $HOME/scanner/gsmap_env/venv/bin/python -W ignore"
FF="taskset -c 0-7 nice -n 10 env FFS_ROOT=$HOME/scanner/StereoDepthSeg $HOME/scanner/StereoDepthSeg/venv_ffs/bin/python -W ignore"
S=scan3d/gsmap/gsm_ffs_ba3.py
wait_free() {
  while true; do
    g=$(nvidia-smi --query-compute-apps=pid --format=csv,noheader 2>/dev/null | grep -c .)
    p=$(pgrep -af python | grep -E 'gsm_[a-z0-9_]+\.py|train|ffs[a-z0-9_]*\.py|kf_ba|realism/r_' | grep -c .)
    [ "$g" = 0 ] && [ "$p" = 0 ] && return
    echo "$(date '+%F %T') wait: gpu procs $g, heavy python $p" >> $O/logs/wait.log; sleep 30
  done
}
run_step() {
  local st=$1; shift
  for try in 1 2; do
    wait_free
    echo "$(date '+%F %T') START $st try $try" >> $O/run.log
    "$@" >> $O/logs/$st.log 2>&1; rc=$?
    echo "$(date '+%F %T') END $st rc $rc" >> $O/run.log
    [ $rc = 0 ] && return 0
  done
  echo "$(date '+%F %T') STOP: $st failed twice" >> $O/run.log; exit 1
}
for st in "$@"; do
  case $st in
    ctrl|p2|p3|wffs) run_step $st $FF $S $st ;;
    pfuse|wprep|s4m|rfuse|combine|fused) run_step $st $GS $S $st ;;
  esac
done
echo "$(date '+%F %T') DONE $*" >> $O/run.log

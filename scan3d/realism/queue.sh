#!/bin/bash
# realism_20261129 master queue (resumable: queue/<item>.done markers; each item itself resumable). One job at a time.
# Before every item: no GPU process and no heavy python (nvidia-smi + pgrep), checked again by the item's own run_step.
cd /home/system/scanner/StereoDepthSeg-gsmap/scan3d
R=runs/realism_20261129; Q=$R/queue; mkdir -p $Q
log() { echo "$(date '+%F %T') QUEUE $*" >> $R/run.log; }
free() { while true; do g=$(nvidia-smi --query-compute-apps=pid --format=csv,noheader 2>/dev/null | grep -c .)
  p=$(pgrep -af python | grep -E 'gsm_[a-z0-9_]+\.py|train|ffs[a-z0-9_]*\.py|kf_ba|plane_diag|appear/a[0-9]|a[0-9]_[a-z0-9]+\.py|realism/r_' | grep -c .)
  [ "$g" = 0 ] && [ "$p" = 0 ] && return; sleep 30; done; }
item() { local n=$1; shift; [ -e $Q/$n.done ] && return 0; free; log "START $n"; "$@"; rc=$?; log "END $n rc $rc"; [ $rc = 0 ] && date '+%F %T' > $Q/$n.done; return 0; }
[ -e $Q/STOP ] && exit 0
for it in $(cat $R/queue.txt); do
  [ -e $Q/STOP ] && { log "STOP file"; exit 0; }
  case $it in
    appear_*) arm=${it#appear_}; item $it bash -c "cd appear && bash run_e1.sh ${arm%_s*} ${arm##*_s}" ;;
    appear_judges) ;;
    c[0-9][0-9]*|seed[0-9]*|twin*) item $it bash realism/run_c.sh $it "$(cat $R/$it/override.txt)" $(cat $R/$it/steps.txt 2>/dev/null) ;;
    judges) item $it bash appear/run_all.sh ;;
    *) log "unknown item $it" ;;
  esac
done
log "QUEUE EMPTY"

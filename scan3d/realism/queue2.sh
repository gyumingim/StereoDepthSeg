#!/bin/bash
# realism_20261129 master queue v2: re-reads queue.txt after every item (append items while it runs). Resumable via queue/<item>.done.
# Item kinds: seedN / cNN* / twin* -> run_c.sh with $R/<item>/override.txt [+ steps.txt]; cmd_* -> bash $R/cmds/<item>.sh
# Before every item: no GPU compute process and no heavy python (nvidia-smi + pgrep). Waits for the old queue.sh to exit first.
cd /home/system/scanner/StereoDepthSeg-gsmap/scan3d
R=runs/realism_20261129; Q=$R/queue; mkdir -p $Q
log() { echo "$(date '+%F %T') QUEUE2 $*" >> $R/run.log; }
while pgrep -f "realism/queue.sh" > /dev/null; do sleep 30; done
free() { while true; do g=$(nvidia-smi --query-compute-apps=pid --format=csv,noheader 2>/dev/null | grep -c .)
  p=$(pgrep -af python | grep -E 'gsm_[a-z0-9_]+\.py|train|ffs[a-z0-9_]*\.py|kf_ba|plane_diag|appear/a[0-9]|a[0-9]_[a-z0-9]+\.py|realism/r_' | grep -c .)
  [ "$g" = 0 ] && [ "$p" = 0 ] && return; sleep 30; done; }
while true; do
  [ -e $Q/STOP ] && { log "STOP file"; exit 0; }
  it=""; for x in $(cat $R/queue.txt); do [ -e $Q/$x.done ] || [ -e $Q/$x.failed ] || { it=$x; break; }; done
  [ -z "$it" ] && { sleep 60; continue; }
  free; log "START $it"
  case $it in
    cmd_*) bash $R/cmds/$it.sh >> $R/cmds/$it.log 2>&1 ;;
    *) bash realism/run_c.sh $it "$(cat $R/$it/override.txt)" $(cat $R/$it/steps.txt 2>/dev/null) ;;
  esac
  rc=$?; log "END $it rc $rc"
  if [ $rc = 0 ]; then date '+%F %T' > $Q/$it.done; else n=$(cat $Q/$it.tries 2>/dev/null || echo 0); n=$((n+1)); echo $n > $Q/$it.tries; [ $n -ge 2 ] && date > $Q/$it.failed; fi
done

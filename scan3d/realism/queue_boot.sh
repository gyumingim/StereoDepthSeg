#!/bin/bash
# realism_20261129 auto-resume after a reboot / power loss (11-30). Started by the Windows task "scan3d_realism_queue" (at logon + every
# 15 min, hidden). flock: only one queue2 at a time; if one is already running this exits at once. queue2 resumes from queue/<item>.done,
# run_c.sh from <cycle>/logs/<step>.done, gsm_train from gs/ckpt.pt (--ckpt-every 2500). Remove the task: schtasks /delete /tn scan3d_realism_queue /f
cd /home/system/scanner/StereoDepthSeg-gsmap/scan3d
R=runs/realism_20261129
exec 9> $R/queue/.boot.lock
flock -n 9 || exit 0
pgrep -f "realism/queue2.sh" > /dev/null && exit 0
echo "$(date '+%F %T') BOOT queue_boot start (uptime $(cut -d' ' -f1 /proc/uptime)s)" >> $R/run.log
bash realism/queue2.sh

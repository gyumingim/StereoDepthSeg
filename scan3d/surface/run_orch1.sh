#!/bin/bash
# surface_20261205: wait for PGSR full training -> B post (GPU part) -> MonoSDF smoke (1000 iters) ; B texture continues on CPU.
R=/home/system/scanner/StereoDepthSeg-gsmap/scan3d/runs/surface_20261205; SF=/home/system/scanner/StereoDepthSeg-gsmap/scan3d/surface
until grep -q "end .*pgsr/full" $R/pgsr/train_runs.log; do sleep 30; done
echo "$(date '+%F %T') train end seen" >> $R/orch1.log
nohup bash $SF/run_B_post.sh full > /dev/null 2>&1 < /dev/null &
until grep -q "GPU DONE\|FAILED" $R/pgsr/full/post.log 2>/dev/null; do sleep 20; done
echo "$(date '+%F %T') B gpu part done: $(tail -1 $R/pgsr/full/post.log)" >> $R/orch1.log
bash $SF/run_C_train.sh smoke 1000
echo "$(date '+%F %T') monosdf smoke done" >> $R/orch1.log

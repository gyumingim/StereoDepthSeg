#!/bin/bash
# surface_20261205: OpenMVS RefineMesh of the MonoSDF v2 observed-space mesh on the laptop karma (docker openmvs/openmvs-ubuntu, AGPL),
# then pull back, re-bake neural colours with --no-snap, render a check image. Desktop side stays light (rsync + 1 min bake at nice 10).
# Prereq: s_openmvs_refine.py export runs/surface_20261205/monosdf_v2/refine  (scene/sparse + scene/images symlinks).
# Usage: run_refine_karma.sh [STEP]   STEP = keep every STEP-th exported image (1 = all 493).
set -u
SC=/home/system/scanner/StereoDepthSeg-gsmap/scan3d; SF=$SC/surface; V2=$SC/runs/surface_20261205/monosdf_v2; R=$V2/refine; B=$V2/bake
KH=karma@100.126.163.103; KW=scan3d_worker/openmvs; IMG=${IMG:-openmvs/openmvs-ubuntu:latest}
MPY="nice -n 10 $HOME/scanner/monosdf_env/venv/bin/python -W ignore"
OPTS=${OPTS:-"--resolution-level 0 --scales 2 --scale-step 0.5 --max-views 8 --regularity-weight 0.5 --decimate 1 --close-holes 0 --ensure-edge-size 1 --use-cuda 0"}
log() { echo "$(date '+%F %T') $*" | tee -a $R/chain.log; }
ssh -o ConnectTimeout=10 $KH true || { log "karma unreachable"; exit 1; }
ssh $KH "mkdir -p ~/$KW && df -BG --output=avail ~ | tail -1 && free -g | sed -n 2p"
FREE=$(ssh $KH "df -BG --output=avail ~ | tail -1 | tr -dc 0-9"); log "karma free disk ${FREE} GB"
[ "$FREE" -ge 5 ] || { log "karma disk too tight (< 5 GB)"; exit 1; }
ssh $KH "docker image inspect $IMG >/dev/null 2>&1 || docker pull $IMG" >> $R/chain.log 2>&1 || { log "docker pull FAILED"; exit 1; }
log "rsync scene + mesh to karma"
rsync -aL $R/scene/ $KH:$KW/scene/ && rsync -a $B/cull.ply $KH:$KW/mesh.ply || { log "rsync FAILED"; exit 1; }
log "InterfaceCOLMAP + RefineMesh ($OPTS)"
ssh $KH "cd ~/$KW && docker run --rm -u \$(id -u):\$(id -g) -v \$PWD:/w -w /w $IMG bash -c '
  P=\$(dirname \$(command -v RefineMesh 2>/dev/null || ls /usr/local/bin/OpenMVS/RefineMesh /openMVS_build/bin/RefineMesh 2>/dev/null | head -1)); export PATH=\$P:\$PATH
  InterfaceCOLMAP -i scene -o scene.mvs --image-folder scene/images > interface.log 2>&1 &&
  /usr/bin/time -v RefineMesh scene.mvs -m mesh.ply -o refined.mvs $OPTS > refine.log 2> refine_time.log'" ; rc=$?
rsync -a "$KH:$KW/*.log" $R/ ; rsync -a $KH:$KW/refined.ply $R/ 2>/dev/null
log "karma rc=$rc; $(grep -E 'Maximum resident|Elapsed' $R/refine_time.log 2>/dev/null | tr '\n' ' ')"
[ -f $R/refined.ply ] || { log "no refined.ply"; exit 1; }
$MPY $SF/s_openmvs_refine.py prep $R $R/refined.ply $B >> $R/chain.log 2>&1 || { log "prep FAILED"; exit 1; }
CK=$(python3 -c "import json;print(json.load(open('$B/bake.json'))['ckpt'])"); TS=$(dirname $(dirname $(dirname $CK))); D=$SC/runs/surface_20261205/monosdf/data/scan1   # v2 trained on the v1 data folder
log "bake --no-snap (ckpt $CK)"
source $HOME/scanner/gsplat_env/env.sh; export OMP_NUM_THREADS=8 PYTHONUNBUFFERED=1 PYTHONPATH=$SF
( cd ~/scanner/monosdf_env/src/code && $MPY $SF/s_monosdf_bake.py bake $R/bake $TS/runconf.conf $CK $D --no-snap ) >> $R/chain.log 2>&1 || { log "bake FAILED"; exit 1; }
$MPY $SF/s_monosdf_bake.py render $R/bake /mnt/c/Users/a3162/scan3d_handoff/site/neural/v2_rgb.json $R/check_v2cam.png >> $R/chain.log 2>&1
log "done"

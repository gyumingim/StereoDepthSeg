#!/bin/bash
# surface_20261205: OpenMVS RefineMesh of the MonoSDF v2 observed-space mesh on the DESKTOP CPU (GPU stays free for training),
# then prep + neural re-bake (--no-snap) + check render. OpenMVS 2.4.0 from conda-forge (AGPL) in ~/scanner/openmvs_env/mvs:
#   micromamba create -p ~/scanner/openmvs_env/mvs -c conda-forge openmvs
# Prereq: s_openmvs_refine.py export runs/surface_20261205/monosdf_v2/refine.  Run 2026-12-06: 38 min, peak RSS 8.9 GB.
set -u
SC=/home/system/scanner/StereoDepthSeg-gsmap/scan3d; SF=$SC/surface; V2=$SC/runs/surface_20261205/monosdf_v2; R=$V2/refine; B=$V2/bake
MB=$HOME/scanner/openmvs_env/mvs/bin; MPY="nice -n 10 $HOME/scanner/monosdf_env/venv/bin/python -W ignore"
OPTS=${OPTS:-"--resolution-level 0 --scales 2 --scale-step 0.5 --max-views 8 --regularity-weight 0.5 --decimate 1 --close-holes 0 --cuda-device -2 --max-threads 4"}
log() { echo "$(date '+%F %T') $*" | tee -a $R/chain.log; }
cd $R
# image folder must be absolute: a relative one is resolved against the input folder (scene/scene/images)
CUDA_VISIBLE_DEVICES= nice -n 19 $MB/InterfaceCOLMAP -i scene -o scene.mvs --image-folder $R/scene/images/ --max-threads 4 > interface.log 2>&1 || { log "InterfaceCOLMAP FAILED"; exit 1; }
log "RefineMesh CPU only ($OPTS)"
CUDA_VISIBLE_DEVICES= OMP_NUM_THREADS=4 nice -n 19 /usr/bin/time -v $MB/RefineMesh -i scene.mvs -m $B/cull.ply -o refined.mvs $OPTS > refine.log 2> refine_time.log
log "RefineMesh rc=$?; $(grep -E 'Maximum resident|Elapsed' refine_time.log | tr '\n' ' ')"
[ -f $R/refined.ply ] || { log "no refined.ply"; exit 1; }
$MPY $SF/s_openmvs_refine.py prep $R $R/refined.ply $B >> $R/chain.log 2>&1 || { log "prep FAILED"; exit 1; }
CK=$(python3 -c "import json;print(json.load(open('$B/bake.json'))['ckpt'])"); TS=$(dirname $(dirname $(dirname $CK))); D=$SC/runs/surface_20261205/monosdf/data/scan1   # v2 trained on the v1 data folder
source $HOME/scanner/gsplat_env/env.sh; export TORCH_CUDA_ARCH_LIST=12.0 OMP_NUM_THREADS=8 PYTHONUNBUFFERED=1 PYTHONPATH=$SF
( cd ~/scanner/monosdf_env/src/code && $MPY $SF/s_monosdf_bake.py bake $R/bake $TS/runconf.conf $CK $D --no-snap ) >> $R/chain.log 2>&1 || { log "bake FAILED"; exit 1; }
$MPY $SF/s_monosdf_bake.py render $R/bake /mnt/c/Users/a3162/scan3d_handoff/site/neural/v2_rgb.json $R/check_v2cam.png >> $R/chain.log 2>&1
log "done"

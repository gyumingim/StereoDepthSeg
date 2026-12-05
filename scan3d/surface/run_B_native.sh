#!/bin/bash
# surface_20261205 task B: PGSR 'native' TSDF recipe on the rendered PGSR depths (CPU) -> metrics -> texture -> site/mvsa/pgsr_native.glb
R=/home/system/scanner/StereoDepthSeg-gsmap/scan3d/runs/surface_20261205; O=$R/pgsr/full/mesh_native; mkdir -p $O
SF=/home/system/scanner/StereoDepthSeg-gsmap/scan3d/surface; MV=/home/system/scanner/StereoDepthSeg-gsmap/scan3d/mvsa; V2=/home/system/scanner/StereoDepthSeg-gsmap/scan3d/runs/gsmap_20261125_121801_v2
PY="nice -n 10 $HOME/scanner/gsmap_env/venv/bin/python -W ignore"; export OMP_NUM_THREADS=6 PYTHONUNBUFFERED=1; S=/mnt/c/Users/a3162/scan3d_handoff/site/mvsa
log() { echo "$(date '+%F %T') $*" >> $O/chain.log; }
[ -f $O/pgsr_native.ply ] || { $PY $SF/s_o3d_tsdf.py $R/pgsr/full/depth $O/pgsr_native.ply > $O/tsdf.log 2>&1 || { log "tsdf FAILED"; exit 1; }; }; log "tsdf done"
bash $SF/run_D_metrics.sh pgsr_native $O/pgsr_native.ply; log "metrics done"
cd $MV
$PY ../gsmap/gsm_texture3.py $O/pgsr_native.ply $O/pgsr_native_tex7k.glb --atlas 8192 --no-gain 1 --drop-views 0 --fill-all 1 --chunk 0.75 --hole-max 0.1 \
  --unseen-max 0.0025 --dump $V2/ba_partners2/run/dump_ba --gt lensonly --rec $V2/rec --cap 7168 > $O/tex.log 2>&1 || { log "tex FAILED"; exit 1; }
if [ $(stat -c %s $O/pgsr_native_tex7k.glb) -le 80000000 ]; then cp $O/pgsr_native_tex7k.glb $S/pgsr_native.glb; else $PY m_glb_shrink.py $O/pgsr_native_tex7k.glb $S/pgsr_native.glb 80e6 >> $O/chain.log 2>&1; fi
log "tex done $(stat -c %s $S/pgsr_native.glb)"; log "ALL DONE"

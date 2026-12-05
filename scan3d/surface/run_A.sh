#!/bin/bash
# surface_20261205 task A chain (CPU): TSDF of the c05b3 2DGS median depth (s_gs2d_depth.py output, key F) with the SAME m_mesh.tsdf settings
# as c05pl / MVSA meshes -> texture with the same gsm_texture3 chain as run_plane_mesh.sh (cap 7168) -> GLB <= 80 MB -> site/mvsa/gs2d_c05b3.glb
cd ~/scanner/StereoDepthSeg-gsmap/scan3d/mvsa
R=$PWD/../runs/surface_20261205; M=$R/gs2d; mkdir -p $M; V2=$PWD/../runs/gsmap_20261125_121801_v2
PY="nice -n 10 $HOME/scanner/gsmap_env/venv/bin/python -W ignore"; export OMP_NUM_THREADS=8 PYTHONUNBUFFERED=1
log() { echo "$(date '+%F %T') $*" >> $M/chain.log; }
S=/mnt/c/Users/a3162/scan3d_handoff/site/mvsa
if [ ! -f $M/gs2d_tsdf.ply ]; then
  $PY m_mesh.py tsdf $M/depth F $M/gs2d_tsdf.ply > $M/tsdf.log 2>&1 || { log "tsdf FAILED"; exit 1; }; log "tsdf done"
fi
$PY ../gsmap/gsm_texture3.py $M/gs2d_tsdf.ply $M/gs2d_tex7k.glb --atlas 8192 --no-gain 1 --drop-views 0 --fill-all 1 --chunk 0.75 --hole-max 0.1 \
  --unseen-max 0.0025 --dump $V2/ba_partners2/run/dump_ba --gt lensonly --rec $V2/rec --cap 7168 > $M/tex.log 2>&1 || { log "tex FAILED"; exit 1; }
log "tex done $(stat -c %s $M/gs2d_tex7k.glb)"
if [ $(stat -c %s $M/gs2d_tex7k.glb) -le 80000000 ]; then cp $M/gs2d_tex7k.glb $S/gs2d_c05b3.glb; else $PY m_glb_shrink.py $M/gs2d_tex7k.glb $S/gs2d_c05b3.glb 80e6 >> $M/chain.log 2>&1; fi
ls -l $S/gs2d_c05b3.glb >> $M/chain.log; log "ALL DONE"

#!/bin/bash
# mvsa plane_v1 mesh chain (CPU, sequential; TSDF extraction ~14 GB RAM): TSDF of plane_v1/depth_pe (key F; vm border already removed in
# p_snap) with the SAME m_mesh.tsdf settings as the c05pl / MVSA meshes -> mesh metrics (holes = area within 5 cm of each c05pl plane,
# flatarea = area-sampled flatness) for c05pl, MVSA checked, MVSA raw, new -> shading views -> texture (same gsm_texture3 chain as
# run_mesh2.sh, cap 7168) -> GLB <= 80 MB (m_glb_shrink re-encodes the atlas only if needed).  log: plane_v1/mesh/chain.log
cd ~/scanner/StereoDepthSeg-gsmap/scan3d/mvsa
R=$PWD/../runs/mvsa_20261205; P=$R/plane_v1; M=$P/mesh; mkdir -p $M; C5=$PWD/../runs/realism_20261129/c05pl/mesh; V2=$PWD/../runs/gsmap_20261125_121801_v2
PY="nice -n 10 $HOME/scanner/gsmap_env/venv/bin/python -W ignore"; export OMP_NUM_THREADS=8 PYTHONUNBUFFERED=1
log() { echo "$(date '+%F %T') $*" >> $M/chain.log; }
S=/mnt/c/Users/a3162/scan3d_handoff/site/mvsa
MS="$C5/c05pl_tsdf.ply $R/mesh/mvsa_chk_tsdf.ply $R/mesh/mvsa_raw_tsdf.ply $M/mvsa_plane_tsdf.ply"
if [ ! -f $M/mvsa_plane_tsdf.ply ]; then
  $PY m_mesh.py tsdf $P/depth_pe F $M/mvsa_plane_tsdf.ply > $M/tsdf.log 2>&1 || { log "tsdf FAILED"; exit 1; }; log "tsdf done"
fi
$PY m_mesh.py holes $M/holes.json $MS > $M/holes.log 2>&1 || log "holes FAILED"; log "holes done"
$PY m_mesh.py flatarea $M/flatarea.json $MS > $M/flatarea.log 2>&1 || log "flatarea FAILED"; log "flatarea done"
$PY m_meshview.py $M/meshview4.jpg 625,1618,1057,3299 "c05pl (FFS+면)=$C5/c05pl_tsdf.ply" "MVSA (검사 통과)=$R/mesh/mvsa_chk_tsdf.ply" "MVSA 원본=$R/mesh/mvsa_raw_tsdf.ply" "MVSA+면+가장자리=$M/mvsa_plane_tsdf.ply" > $M/meshview.log 2>&1 || log "meshview FAILED"
cp $M/meshview4.jpg $S/meshview4.jpg; log "meshview done"
$PY ../gsmap/gsm_texture3.py $M/mvsa_plane_tsdf.ply $M/mvsa_plane_tex7k.glb --atlas 8192 --no-gain 1 --drop-views 0 --fill-all 1 --chunk 0.75 --hole-max 0.1 \
  --unseen-max 0.0025 --dump $V2/ba_partners2/run/dump_ba --gt lensonly --rec $V2/rec --cap 7168 > $M/tex.log 2>&1 || { log "tex FAILED"; exit 1; }
log "tex done $(stat -c %s $M/mvsa_plane_tex7k.glb)"
if [ $(stat -c %s $M/mvsa_plane_tex7k.glb) -le 80000000 ]; then cp $M/mvsa_plane_tex7k.glb $S/mvsa_plane.glb; else $PY m_glb_shrink.py $M/mvsa_plane_tex7k.glb $S/mvsa_plane.glb 80e6 >> $M/chain.log 2>&1; fi
cp $M/mvsa_plane_tex7k.json $S/mvsa_plane_tex7k.json 2>/dev/null; ls -l $S >> $M/chain.log; log "ALL DONE"

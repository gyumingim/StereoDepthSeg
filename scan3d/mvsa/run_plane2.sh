#!/bin/bash
# mvsa plane_v1 v2 chain (CPU, sequential): p_snap P_STRICT=1 -> depth_pe2; m_metrics (MVSAP = v1, MVSAP2 = v2) -> met2; TSDF (same
# m_mesh.tsdf settings) -> mesh2/mvsa_plane2_tsdf.ply; holes / flatarea / p_meshflat for c05pl, MVSA checked, MVSA raw, v1, v2; shading
# views; texture (same gsm_texture3 chain, cap 7168) -> site/mvsa/mvsa_plane.glb (<= 80 MB).  log: plane_v1/mesh2/chain.log
cd ~/scanner/StereoDepthSeg-gsmap/scan3d/mvsa
R=$PWD/../runs/mvsa_20261205; P=$R/plane_v1; M=$P/mesh2; mkdir -p $M; C5=$PWD/../runs/realism_20261129/c05pl/mesh; V2=$PWD/../runs/gsmap_20261125_121801_v2
PY="nice -n 10 $HOME/scanner/gsmap_env/venv/bin/python -W ignore"; export OMP_NUM_THREADS=8 PYTHONUNBUFFERED=1
log() { echo "$(date '+%F %T') $*" >> $M/chain.log; }
S=/mnt/c/Users/a3162/scan3d_handoff/site/mvsa
[ -f $P/depth_pe2/meta.json ] || { P_STRICT=1 $PY p_snap.py $P/depth_pe2 > $P/snap2.log 2>&1 || { log "snap2 FAILED"; exit 1; }; }; log "snap2 done"
mkdir -p $P/met2; $PY m_metrics.py $P/met2 $R/depth_all MVSAP=$P/depth_pe MVSAP2=$P/depth_pe2 > $P/met2/metrics.log 2>&1 || log "metrics FAILED"; log "metrics done"
[ -f $M/mvsa_plane2_tsdf.ply ] || { $PY m_mesh.py tsdf $P/depth_pe2 F $M/mvsa_plane2_tsdf.ply > $M/tsdf.log 2>&1 || { log "tsdf FAILED"; exit 1; }; }; log "tsdf done"
MS="$C5/c05pl_tsdf.ply $R/mesh/mvsa_chk_tsdf.ply $R/mesh/mvsa_raw_tsdf.ply $P/mesh/mvsa_plane_tsdf.ply $M/mvsa_plane2_tsdf.ply"
$PY m_mesh.py holes $M/holes.json $MS > $M/holes.log 2>&1 || log "holes FAILED"
$PY m_mesh.py flatarea $M/flatarea.json $MS > $M/flatarea.log 2>&1 || log "flatarea FAILED"
$PY p_meshflat.py $M/meshflat.json $MS > $M/meshflat.log 2>&1 || log "meshflat FAILED"; log "mesh metrics done"
$PY m_meshview.py $M/meshview5.jpg 625,1618,1057,3299 "c05pl (FFS+면)=$C5/c05pl_tsdf.ply" "MVSA 교차확인=$R/mesh/mvsa_chk_tsdf.ply" "MVSA 원본=$R/mesh/mvsa_raw_tsdf.ply" "새 v1=$P/mesh/mvsa_plane_tsdf.ply" "새 v2 (최종)=$M/mvsa_plane2_tsdf.ply" > $M/meshview.log 2>&1 || log "meshview FAILED"
cp $M/meshview5.jpg $S/meshview5.jpg; log "meshview done"
$PY ../gsmap/gsm_texture3.py $M/mvsa_plane2_tsdf.ply $M/mvsa_plane2_tex7k.glb --atlas 8192 --no-gain 1 --drop-views 0 --fill-all 1 --chunk 0.75 --hole-max 0.1 \
  --unseen-max 0.0025 --dump $V2/ba_partners2/run/dump_ba --gt lensonly --rec $V2/rec --cap 7168 > $M/tex.log 2>&1 || { log "tex FAILED"; exit 1; }
B=$(stat -c %s $M/mvsa_plane2_tex7k.glb); log "tex done $B"
if [ $B -le 80000000 ]; then cp $M/mvsa_plane2_tex7k.glb $S/mvsa_plane.glb; else $PY m_glb_shrink.py $M/mvsa_plane2_tex7k.glb $S/mvsa_plane.glb 80e6 >> $M/chain.log 2>&1; fi
ls -l $S/mvsa_plane.glb >> $M/chain.log; log "ALL DONE"

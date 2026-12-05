#!/bin/bash
# mvsa_20261205 step 4b: hybrid (FFS + checked-MVSA fill) TSDF, area-sampled flatness + holes for all meshes, textures (cap 7168 so the
# GLB stays <= 80 MB; c05pl used cap 8192 -> 78.6 MB, MVSA cap 8192 gave 86 MB). Sequential (memory: TSDF extraction ~14 GB).
cd ~/scanner/StereoDepthSeg-gsmap/scan3d/mvsa
R=$PWD/../runs/mvsa_20261205; M=$R/mesh; C5=$PWD/../runs/realism_20261129/c05pl/mesh; V2=$PWD/../runs/gsmap_20261125_121801_v2
PY="nice -n 10 $HOME/scanner/gsmap_env/venv/bin/python -W ignore"; export OMP_NUM_THREADS=8 PYTHONUNBUFFERED=1
log() { echo "$(date '+%F %T') $*" >> $M/chain2.log; }
$PY m_mesh.py tsdf $R/depth_hyb F $M/hyb_tsdf.ply > $M/tsdf_hyb.log 2>&1 || { log "tsdf hyb FAILED"; exit 1; }; log "tsdf hyb done"
$PY m_mesh.py flatarea $M/flatarea_all.json $C5/c05pl_tsdf.ply $C5/c05b3r_tsdf.ply $M/mvsa_chk_tsdf.ply $M/mvsa_raw_tsdf.ply $M/hyb_tsdf.ply > $M/flatarea_all.log 2>&1 || log "flatarea FAILED"
(cd ../realism && $PY r_c05pl_mesh.py flat $M/flatness_all.json $C5/c05pl_tsdf.ply $C5/c05b3r_tsdf.ply $M/mvsa_chk_tsdf.ply $M/mvsa_raw_tsdf.ply $M/hyb_tsdf.ply > $M/flat_all.log 2>&1) || log "flat FAILED"
$PY m_mesh.py holes $M/holes_all.json $C5/c05pl_tsdf.ply $C5/c05b3r_tsdf.ply $M/mvsa_chk_tsdf.ply $M/mvsa_raw_tsdf.ply $M/hyb_tsdf.ply > $M/holes_all.log 2>&1 || log "holes FAILED"
log "metrics done"
S=/mnt/c/Users/a3162/scan3d_handoff/site/mvsa
for n in mvsa_chk hyb; do
  $PY ../gsmap/gsm_texture3.py $M/${n}_tsdf.ply $S/${n}_tex7k.glb --atlas 8192 --no-gain 1 --drop-views 0 --fill-all 1 --chunk 0.75 --hole-max 0.1 \
    --unseen-max 0.0025 --dump $V2/ba_partners2/run/dump_ba --gt lensonly --rec $V2/rec --cap 7168 > $M/tex_$n.log 2>&1 || { log "tex $n FAILED"; continue; }
  log "tex $n done"
done
ls -l $S >> $M/chain2.log; log "ALL DONE"

#!/bin/bash
# mvsa_20261205 step 4 chain (CPU after the MVSA all-keyframe run). Logs: runs/mvsa_20261205/mesh/chain.log
cd ~/scanner/StereoDepthSeg-gsmap/scan3d/mvsa
R=$PWD/../runs/mvsa_20261205; M=$R/mesh; mkdir -p $M
PY="nice -n 10 $HOME/scanner/gsmap_env/venv/bin/python -W ignore"
export OMP_NUM_THREADS=8 PYTHONUNBUFFERED=1
log() { echo "$(date '+%F %T') $*" >> $M/chain.log; }
while [ ! -f $R/depth_all/meta.json ]; do sleep 20; done
log "depth_all done"
$PY m_mesh.py chk $R/depth_all $R/depth_all_chk > $M/chk.log 2>&1 || { log "chk FAILED"; exit 1; }
log "chk done"
$PY m_mesh.py tsdf $R/depth_all_chk F $M/mvsa_chk_tsdf.ply > $M/tsdf_chk.log 2>&1 || { log "tsdf chk FAILED"; exit 1; }
log "tsdf chk done"
$PY m_mesh.py tsdf $R/depth_all_chk V $M/mvsa_raw_tsdf.ply > $M/tsdf_raw.log 2>&1 || { log "tsdf raw FAILED"; exit 1; }
log "tsdf raw done"
C5=$PWD/../runs/realism_20261129/c05pl/mesh
(cd ../realism && $PY r_c05pl_mesh.py flat $M/flatness.json $C5/c05pl_tsdf.ply $C5/c05b3r_tsdf.ply $M/mvsa_chk_tsdf.ply $M/mvsa_raw_tsdf.ply > $M/flat.log 2>&1) || log "flat FAILED"
log "flat done"
$PY m_mesh.py holes $M/holes.json $C5/c05pl_tsdf.ply $C5/c05b3r_tsdf.ply $M/mvsa_chk_tsdf.ply $M/mvsa_raw_tsdf.ply > $M/holes.log 2>&1 || log "holes FAILED"
log "holes done"
V2=$PWD/../runs/gsmap_20261125_121801_v2; mkdir -p /mnt/c/Users/a3162/scan3d_handoff/site/mvsa
$PY ../gsmap/gsm_texture3.py $M/mvsa_chk_tsdf.ply /mnt/c/Users/a3162/scan3d_handoff/site/mvsa/mvsa_chk_tex.glb --atlas 8192 --no-gain 1 --drop-views 0 \
  --fill-all 1 --chunk 0.75 --hole-max 0.1 --unseen-max 0.0025 --dump $V2/ba_partners2/run/dump_ba --gt lensonly --rec $V2/rec --cap 8192 > $M/tex.log 2>&1 || { log "tex FAILED"; exit 1; }
ls -l /mnt/c/Users/a3162/scan3d_handoff/site/mvsa/ >> $M/chain.log
log "ALL DONE"

#!/bin/bash
# surface_20261205 task B post: (GPU) PGSR plane depth -> our camera (s_pgsr_depth.py) -> SAME m_mesh.tsdf as c05pl/MVSA/2DGS -> PGSR's own
# render.py TSDF (open3d, voxel 1 cm, trunc 4 cm, max depth 5 m, largest cluster) ; "GPU DONE" ; (CPU) texture both (same gsm_texture3 chain,
# cap 7168) -> GLB <= 80 MB -> site/mvsa/pgsr.glb (our TSDF) and site/mvsa/pgsr_native.glb (PGSR TSDF).   bash run_B_post.sh RUN_NAME
R=/home/system/scanner/StereoDepthSeg-gsmap/scan3d/runs/surface_20261205/pgsr; O=$R/$1; M=$O/mesh_ours; mkdir -p $M
V2=/home/system/scanner/StereoDepthSeg-gsmap/scan3d/runs/gsmap_20261125_121801_v2; S=/mnt/c/Users/a3162/scan3d_handoff/site/mvsa
MV=/home/system/scanner/StereoDepthSeg-gsmap/scan3d/mvsa; SF=/home/system/scanner/StereoDepthSeg-gsmap/scan3d/surface
GPY="nice -n 10 $HOME/scanner/gsmap_env/venv/bin/python -W ignore"; PPY="nice -n 10 $HOME/scanner/pgsr_env/venv/bin/python -W ignore"
export OMP_NUM_THREADS=8 PYTHONUNBUFFERED=1
log() { echo "$(date '+%F %T') $*" >> $O/post.log; }
source $HOME/scanner/gsplat_env/env.sh; export PYTHONPATH=$HOME/scanner/pgsr_env/shim
cd ~/scanner/pgsr_env/src
[ -f $O/depth/meta.json ] || { $PPY $SF/s_pgsr_depth.py $R/data $O $O/depth > $O/depth.log 2>&1 || { log "depth FAILED"; exit 1; }; }; log "depth done"
cd $MV
[ -f $M/pgsr_tsdf.ply ] || { $GPY m_mesh.py tsdf $O/depth F $M/pgsr_tsdf.ply > $M/tsdf.log 2>&1 || { log "tsdf FAILED"; exit 1; }; }; log "tsdf done"
cd ~/scanner/pgsr_env/src
[ -f $O/mesh/tsdf_fusion_post.ply ] || { $PPY render.py -m $O -s $R/data --data_device cpu --max_depth 5.0 --voxel_size 0.01 --skip_test --quiet > $O/render.log 2>&1 || log "native render FAILED"; }
log "native done"; log "GPU DONE"
cd $MV
$GPY ../gsmap/gsm_texture3.py $M/pgsr_tsdf.ply $M/pgsr_tex7k.glb --atlas 8192 --no-gain 1 --drop-views 0 --fill-all 1 --chunk 0.75 --hole-max 0.1 \
  --unseen-max 0.0025 --dump $V2/ba_partners2/run/dump_ba --gt lensonly --rec $V2/rec --cap 7168 > $M/tex.log 2>&1 || { log "tex FAILED"; exit 1; }
if [ $(stat -c %s $M/pgsr_tex7k.glb) -le 80000000 ]; then cp $M/pgsr_tex7k.glb $S/pgsr.glb; else $GPY m_glb_shrink.py $M/pgsr_tex7k.glb $S/pgsr.glb 80e6 >> $O/post.log 2>&1; fi
log "tex ours done $(stat -c %s $S/pgsr.glb)"
if [ -f $O/mesh/tsdf_fusion_post.ply ]; then
  [ -f $O/mesh/pgsr_native_dec.ply ] || $GPY $SF/s_decimate.py $O/mesh/tsdf_fusion_post.ply $O/mesh/pgsr_native_dec.ply >> $O/post.log 2>&1
  $GPY ../gsmap/gsm_texture3.py $O/mesh/pgsr_native_dec.ply $O/mesh/pgsr_native_tex7k.glb --atlas 8192 --no-gain 1 --drop-views 0 --fill-all 1 --chunk 0.75 --hole-max 0.1 \
    --unseen-max 0.0025 --dump $V2/ba_partners2/run/dump_ba --gt lensonly --rec $V2/rec --cap 7168 > $O/mesh/tex.log 2>&1 || { log "tex native FAILED"; exit 1; }
  if [ $(stat -c %s $O/mesh/pgsr_native_tex7k.glb) -le 80000000 ]; then cp $O/mesh/pgsr_native_tex7k.glb $S/pgsr_native.glb; else $GPY m_glb_shrink.py $O/mesh/pgsr_native_tex7k.glb $S/pgsr_native.glb 80e6 >> $O/post.log 2>&1; fi
  log "tex native done $(stat -c %s $S/pgsr_native.glb)"
fi
log "ALL DONE"

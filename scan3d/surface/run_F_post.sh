#!/bin/bash
# surface_20261205 MonoSDF v3 post = run_E_post.sh (cull) + monosdf_v2/run_nocull.sh (--no-cull 1) with v3 paths/data: (GPU) latest checkpoint ->
# s_monosdf_mesh.py cull and --no-cull 1 (room box, 7.5 mm, <= 1.5 M tri) + depth checks; (CPU) floor check vs plane_v1 floor (both), plane_v1 metrics
# (cull mesh, name monosdf_v3) -> gsm_texture3 (same args as v2: fill_all 1, atlas 8192, cap 7168) -> site/mvsa/monosdf_v3.glb, monosdf_v3_nocull.glb.
#   bash run_F_post.sh EXPNAME
R=/home/system/scanner/StereoDepthSeg-gsmap/scan3d/runs/surface_20261205; O=$R/monosdf_v3; M=$O/mesh; N=$O/mesh_nocull; D=$O/data/scan1; mkdir -p $M $N $O/floorchk
SF=/home/system/scanner/StereoDepthSeg-gsmap/scan3d/surface; MV=/home/system/scanner/StereoDepthSeg-gsmap/scan3d/mvsa; V2=/home/system/scanner/StereoDepthSeg-gsmap/scan3d/runs/gsmap_20261125_121801_v2
GPY="nice -n 10 $HOME/scanner/gsmap_env/venv/bin/python -W ignore"; MPY="nice -n 10 $HOME/scanner/monosdf_env/venv/bin/python -W ignore"
export OMP_NUM_THREADS=8 PYTHONUNBUFFERED=1 PYTHONPATH=$SF; S=/mnt/c/Users/a3162/scan3d_handoff/site/mvsa
log() { echo "$(date '+%F %T') post $*" >> $O/chain.log; }
TS=$(ls -d $O/exps/$1_1/*/ | tail -1); CK=$TS/checkpoints/ModelParameters/latest.pth; log "ckpt $CK"
source $HOME/scanner/gsplat_env/env.sh
cd ~/scanner/monosdf_env/src/code
[ -f $M/monosdf_v3.ply ] || { $MPY $SF/s_monosdf_mesh.py $TS/runconf.conf $CK $D $R/pgsr/data/sparse/points3D.txt $M/monosdf_v3.ply > $M/mesh.log 2>&1 || { log "mesh FAILED"; exit 1; }; }
log "mesh cull done"
[ -f $N/monosdf_v3_nocull.ply ] || { $MPY $SF/s_monosdf_mesh.py $TS/runconf.conf $CK $D $R/pgsr/data/sparse/points3D.txt $N/monosdf_v3_nocull.ply --vox 0.0075 --no-cull 1 > $N/mesh.log 2>&1 || { log "mesh nocull FAILED"; exit 1; }; }
log "mesh nocull done"
for ci in 444 348; do $MPY $SF/s_monosdf_depthchk.py $TS/runconf.conf $CK $ci $O/floorchk/depth_v3_$ci.json >> $O/floorchk/depthchk.log 2>&1; done
log "GPU DONE"
$GPY $SF/s_monosdf_floor.py $M/monosdf_v3.ply $D $O/floorchk/v3 > $M/floor.log 2>&1 || log "floor FAILED"
$GPY $SF/s_monosdf_floor.py $N/monosdf_v3_nocull.ply $D $O/floorchk/v3_nocull > $N/floor.log 2>&1 || log "floor nocull FAILED"
bash $SF/run_D_metrics.sh monosdf_v3 $M/monosdf_v3.ply; log "floor+metrics done"
cd $MV
for P in $M/monosdf_v3 $N/monosdf_v3_nocull; do
  $GPY ../gsmap/gsm_texture3.py $P.ply ${P}_tex7k.glb --atlas 8192 --no-gain 1 --drop-views 0 --fill-all 1 --chunk 0.75 --hole-max 0.1 \
    --unseen-max 0.0025 --dump $V2/ba_partners2/run/dump_ba --gt lensonly --rec $V2/rec --cap 7168 > ${P}_tex.log 2>&1 || { log "tex FAILED $P"; exit 1; }
  B=$(basename $P)
  if [ $(stat -c %s ${P}_tex7k.glb) -le 80000000 ]; then cp ${P}_tex7k.glb $S/$B.glb; else $GPY m_glb_shrink.py ${P}_tex7k.glb $S/$B.glb 80e6 >> $O/chain.log 2>&1; fi
  log "tex done $B $(stat -c %s $S/$B.glb)"
done
log "ALL DONE"

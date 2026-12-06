#!/bin/bash
# surface_20261205 MonoSDF v2 post = run_C_post.sh (v1) with v2 paths: (GPU) latest checkpoint -> s_monosdf_mesh.py (room box, 7.5 mm, view cull,
# <= 1.5 M tri); (CPU) plane_v1 metrics (name monosdf_v2) + floor check vs plane_v1 floor (s_monosdf_floor.py) -> texture (same gsm_texture3
# chain, cap 7168) -> site/mvsa/monosdf_v2.glb.   bash run_E_post.sh EXPNAME
R=/home/system/scanner/StereoDepthSeg-gsmap/scan3d/runs/surface_20261205; M=$R/monosdf_v2/mesh; mkdir -p $M
SF=/home/system/scanner/StereoDepthSeg-gsmap/scan3d/surface; MV=/home/system/scanner/StereoDepthSeg-gsmap/scan3d/mvsa; V2=/home/system/scanner/StereoDepthSeg-gsmap/scan3d/runs/gsmap_20261125_121801_v2
GPY="nice -n 10 $HOME/scanner/gsmap_env/venv/bin/python -W ignore"; MPY="nice -n 10 $HOME/scanner/monosdf_env/venv/bin/python -W ignore"
export OMP_NUM_THREADS=8 PYTHONUNBUFFERED=1 PYTHONPATH=$SF; S=/mnt/c/Users/a3162/scan3d_handoff/site/mvsa
log() { echo "$(date '+%F %T') $*" >> $M/chain.log; }
TS=$(ls -d $R/monosdf_v2/exps/$1_1/*/ | tail -1); CK=$TS/checkpoints/ModelParameters/latest.pth; log "ckpt $CK"
source $HOME/scanner/gsplat_env/env.sh
cd ~/scanner/monosdf_env/src/code
[ -f $M/monosdf_v2.ply ] || { $MPY $SF/s_monosdf_mesh.py $TS/runconf.conf $CK $R/monosdf/data/scan1 $R/pgsr/data/sparse/points3D.txt $M/monosdf_v2.ply > $M/mesh.log 2>&1 || { log "mesh FAILED"; exit 1; }; }
for ci in 444 348; do $MPY $SF/s_monosdf_depthchk.py $TS/runconf.conf $CK $ci $R/monosdf_v2/floorchk/depth_v2_$ci.json >> $M/chain.log 2>&1; done
log "mesh done"; log "GPU DONE"
$GPY $SF/s_monosdf_floor.py $M/monosdf_v2.ply $R/monosdf/data/scan1 $R/monosdf_v2/floorchk/v2 > $M/floor.log 2>&1 || log "floor FAILED"
bash $SF/run_D_metrics.sh monosdf_v2 $M/monosdf_v2.ply; log "metrics done"
cd $MV
$GPY ../gsmap/gsm_texture3.py $M/monosdf_v2.ply $M/monosdf_v2_tex7k.glb --atlas 8192 --no-gain 1 --drop-views 0 --fill-all 1 --chunk 0.75 --hole-max 0.1 \
  --unseen-max 0.0025 --dump $V2/ba_partners2/run/dump_ba --gt lensonly --rec $V2/rec --cap 7168 > $M/tex.log 2>&1 || { log "tex FAILED"; exit 1; }
if [ $(stat -c %s $M/monosdf_v2_tex7k.glb) -le 80000000 ]; then cp $M/monosdf_v2_tex7k.glb $S/monosdf_v2.glb; else $GPY m_glb_shrink.py $M/monosdf_v2_tex7k.glb $S/monosdf_v2.glb 80e6 >> $M/chain.log 2>&1; fi
log "tex done $(stat -c %s $S/monosdf_v2.glb)"; log "ALL DONE"

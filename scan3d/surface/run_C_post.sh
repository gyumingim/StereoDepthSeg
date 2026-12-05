#!/bin/bash
# surface_20261205 task C post: (GPU) MonoSDF latest checkpoint -> marching cubes over the room box (7.5 mm) + view cull + <= 1.5 M tri
# (s_monosdf_mesh.py) ; (CPU) metrics -> texture (same gsm_texture3 chain, cap 7168) -> site/mvsa/monosdf.glb.   bash run_C_post.sh EXPNAME
R=/home/system/scanner/StereoDepthSeg-gsmap/scan3d/runs/surface_20261205; M=$R/monosdf/mesh; mkdir -p $M
SF=/home/system/scanner/StereoDepthSeg-gsmap/scan3d/surface; MV=/home/system/scanner/StereoDepthSeg-gsmap/scan3d/mvsa; V2=/home/system/scanner/StereoDepthSeg-gsmap/scan3d/runs/gsmap_20261125_121801_v2
GPY="nice -n 10 $HOME/scanner/gsmap_env/venv/bin/python -W ignore"; MPY="nice -n 10 $HOME/scanner/monosdf_env/venv/bin/python -W ignore"
export OMP_NUM_THREADS=8 PYTHONUNBUFFERED=1; S=/mnt/c/Users/a3162/scan3d_handoff/site/mvsa
log() { echo "$(date '+%F %T') $*" >> $M/chain.log; }
TS=$(ls -d $R/monosdf/exps/$1_1/*/ | tail -1); CK=$TS/checkpoints/ModelParameters/latest.pth; log "ckpt $CK"
source $HOME/scanner/gsplat_env/env.sh
cd ~/scanner/monosdf_env/src/code
[ -f $M/monosdf.ply ] || { $MPY $SF/s_monosdf_mesh.py $TS/runconf.conf $CK $R/monosdf/data/scan1 $R/pgsr/data/sparse/points3D.txt $M/monosdf.ply > $M/mesh.log 2>&1 || { log "mesh FAILED"; exit 1; }; }
log "mesh done"; log "GPU DONE"
bash $SF/run_D_metrics.sh monosdf $M/monosdf.ply; log "metrics done"
cd $MV
$GPY ../gsmap/gsm_texture3.py $M/monosdf.ply $M/monosdf_tex7k.glb --atlas 8192 --no-gain 1 --drop-views 0 --fill-all 1 --chunk 0.75 --hole-max 0.1 \
  --unseen-max 0.0025 --dump $V2/ba_partners2/run/dump_ba --gt lensonly --rec $V2/rec --cap 7168 > $M/tex.log 2>&1 || { log "tex FAILED"; exit 1; }
if [ $(stat -c %s $M/monosdf_tex7k.glb) -le 80000000 ]; then cp $M/monosdf_tex7k.glb $S/monosdf.glb; else $GPY m_glb_shrink.py $M/monosdf_tex7k.glb $S/monosdf.glb 80e6 >> $M/chain.log 2>&1; fi
log "tex done $(stat -c %s $S/monosdf.glb)"; log "ALL DONE"

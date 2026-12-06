#!/bin/bash
# surface_20261205 MonoSDF ablation post for one arm folder runs/surface_20261205/monosdf_ARM (exp "full"):
#  (GPU) latest checkpoint -> s_monosdf_mesh.py --vox 0.0075 --no-cull 1 (= monosdf_v2/run_nocull.sh mesh step; reused if it exists, e.g. v3's
#  run_F_post mesh) -> s_monosdf_bake.py cull (defaults = the v2 bake: >= 2 keyframes, occlusion tol 3 cm / 2 %, drop pieces < 0.05 m^2)
#  -> bake (neural colour, mean appearance embedding of kf 1..493, cap 7168) -> (CPU) s_monosdf_floor.py on bake/cull.ply vs plane_v1 floor
#  -> render the 3 fixed ablation cameras -> s_abl_diag.py arm (depth / normal renders, region numbers cache) -> copy neuraltex.glb to site/mvsa/monosdf_ARM_neuraltex.glb. Each step skipped if its output exists.
#   bash run_G_post.sh ARM [LOGFILE]
ARM=$1; R=/home/system/scanner/StereoDepthSeg-gsmap/scan3d/runs/surface_20261205; O=$R/monosdf_$ARM; N=$O/mesh_nocull; B=$O/bake; D=$O/data/scan1
[ "$ARM" = "v2" ] && D=$R/monosdf/data/scan1   # v2 trained on the v1 data folder
A=$R/ablation; LOG=${2:-$A/chain.log}; mkdir -p $N $B $O/floorchk $A/renders
SF=/home/system/scanner/StereoDepthSeg-gsmap/scan3d/surface; MPY="nice -n 10 $HOME/scanner/monosdf_env/venv/bin/python -W ignore"
export OMP_NUM_THREADS=8 PYTHONUNBUFFERED=1 PYTHONPATH=$SF; S=/mnt/c/Users/a3162/scan3d_handoff/site/mvsa
log() { echo "$(date '+%F %T') post $ARM $*" >> $LOG; }
TS=$(ls -d $O/exps/full_1/*/ | while read t; do [ -f $t/checkpoints/ModelParameters/latest.pth ] && echo $t; done | tail -1); TS=${TS%/}
CK=$TS/checkpoints/ModelParameters/latest.pth; [ -f $CK ] || { log "no checkpoint FAILED"; exit 1; }; log "ckpt $CK"
source $HOME/scanner/gsplat_env/env.sh
cd ~/scanner/monosdf_env/src/code
MESH=$N/monosdf_${ARM}_nocull.ply
[ -f $MESH ] || { $MPY $SF/s_monosdf_mesh.py $TS/runconf.conf $CK $D $R/pgsr/data/sparse/points3D.txt $MESH --vox 0.0075 --no-cull 1 > $N/mesh.log 2>&1 || { log "mesh nocull FAILED"; exit 1; }; }
log "mesh nocull done $(stat -c %s $MESH)"
[ -f $B/cull.json ] || { $MPY $SF/s_monosdf_bake.py cull $MESH $B > $B/cull.log 2>&1 || { log "cull FAILED"; exit 1; }; }
log "cull done $(tr -d '\n' < $B/cull.json | grep -o '"faces_kept": [0-9]*, "kept_pct": [0-9.]*, "area_kept_m2": [0-9.]*, "open_edges": [0-9]*')"
[ -f $B/bake.json ] || { $MPY $SF/s_monosdf_bake.py bake $B $TS/runconf.conf $CK $D > $B/bake.log 2>&1 || { log "bake FAILED"; exit 1; }; }
log "bake done $(stat -c %s $B/neuraltex.glb)"
[ -f $O/floorchk/cull.json ] || { $MPY $SF/s_monosdf_floor.py $B/cull.ply $D $O/floorchk/cull > $O/floorchk/cull_floor.log 2>&1 || log "floor FAILED"; }
log "floor done"
for k in 0 1 2; do [ -f $A/renders/${ARM}_cam$k.png ] || $MPY $SF/s_monosdf_bake.py render $B $A/cams/cam$k.json $A/renders/${ARM}_cam$k.png >> $B/render.log 2>&1 || log "render $k FAILED"; done
log "renders done"
cp $B/neuraltex.glb $S/monosdf_${ARM}_neuraltex.glb && log "site copy done monosdf_${ARM}_neuraltex.glb $(stat -c %s $S/monosdf_${ARM}_neuraltex.glb)"
[ -f $A/diag/${ARM}.npz ] || { $MPY $SF/s_abl_diag.py arm $ARM > $O/diag.log 2>&1 && log "diag done" || log "diag FAILED"; }   # CPU: depth/normal renders, region cache (user 12-06)
log "ALL DONE"

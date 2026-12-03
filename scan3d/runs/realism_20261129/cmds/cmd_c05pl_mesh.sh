# 2026-12-03 c05pl mesh view (user: full 2DGS map + spz cancelled, show meshes instead). CPU only, one heavy step at a time.
# (a) c05pl full fused (inputs/fused_pl) and (b) c05b3r full fused (inputs/fused_moge3br_vitg): TSDF with the ffsonly2 mesh-chain settings
# (realism/r_c05pl_mesh.py tsdf) -> texture with c45/bake.sh (= gsm_texture3 args of the old ffsonly2 bake) ; (c) planes-only mesh; flatness numbers.
cd /home/system/scanner/StereoDepthSeg-gsmap/scan3d; export PYTHONUNBUFFERED=1 OMP_NUM_THREADS=8 OPENBLAS_NUM_THREADS=8 MKL_NUM_THREADS=8 CUDA_VISIBLE_DEVICES=
R=runs/realism_20261129; M=$R/c05pl/mesh; SITE=/mnt/c/Users/a3162/scan3d_handoff/site/c05pl; set -e; mkdir -p $M $SITE
PY="taskset -c 0-7 nice -n 10 $HOME/scanner/gsmap_env/venv/bin/python -W ignore realism/r_c05pl_mesh.py"
echo "start $(date '+%F %T')"
[ -e $M/c05pl_tsdf.ply ] || $PY tsdf $R/inputs/fused_pl $M/c05pl_tsdf.ply
[ -e $M/c05b3r_tsdf.ply ] || $PY tsdf $R/inputs/fused_moge3br_vitg $M/c05b3r_tsdf.ply
$PY flat $M/flatness.json $M/c05pl_tsdf.ply $M/c05b3r_tsdf.ply
[ -e $SITE/c05pl_planes_only.glb ] || $PY planes $SITE/c05pl_planes_only.glb
echo "tsdf done $(date '+%F %T')"
[ -e $SITE/c05pl_tex.glb ] || bash $R/c45/bake.sh $PWD/$M/c05pl_tsdf.ply $SITE/c05pl_tex.glb
echo "tex a done $(date '+%F %T')"
[ -e $SITE/c05b3r_tex.glb ] || bash $R/c45/bake.sh $PWD/$M/c05b3r_tsdf.ply $SITE/c05b3r_tex.glb
echo "tex b done $(date '+%F %T')"
ls -la $SITE

#!/bin/bash
# surface_20261205 task D figures (CPU): photo similarity of the textured GLBs, floor top-down holes, shading views. Args: list of NAME (subset of below)
SF=/home/system/scanner/StereoDepthSeg-gsmap/scan3d/surface; RN=/home/system/scanner/StereoDepthSeg-gsmap/scan3d/runs; C=$RN/surface_20261205/compare; mkdir -p $C
S=/mnt/c/Users/a3162/scan3d_handoff/site; PY="nice -n 10 $HOME/scanner/gsmap_env/venv/bin/python -W ignore"; export OMP_NUM_THREADS=6 PYTHONUNBUFFERED=1
declare -A PLY GLB LAB
PLY[c05pl]=$RN/realism_20261129/c05pl/mesh/c05pl_tsdf.ply;            GLB[c05pl]=$S/c05pl/c05pl_tex.glb;     LAB[c05pl]="c05pl (FFS+면)"
PLY[mvsa_chk]=$RN/mvsa_20261205/mesh/mvsa_chk_tsdf.ply;               GLB[mvsa_chk]=$S/mvsa/mvsa_chk.glb;     LAB[mvsa_chk]="MVSA 검사통과"
PLY[mvsa_plane]=$RN/mvsa_20261205/plane_v1/mesh2/mvsa_plane2_tsdf.ply; GLB[mvsa_plane]=$S/mvsa/mvsa_plane.glb; LAB[mvsa_plane]="MVSA+평면 v2"
PLY[gs2d]=$RN/surface_20261205/gs2d/gs2d_tsdf.ply;                    GLB[gs2d]=$S/mvsa/gs2d_c05b3.glb;      LAB[gs2d]="2DGS c05b3"
PLY[pgsr]=$RN/surface_20261205/pgsr/full/mesh_ours/pgsr_tsdf.ply;     GLB[pgsr]=$S/mvsa/pgsr.glb;            LAB[pgsr]="PGSR"
PLY[monosdf]=$RN/surface_20261205/monosdf/mesh/monosdf.ply;           GLB[monosdf]=$S/mvsa/monosdf.glb;      LAB[monosdf]="MonoSDF"
P=""; F=""; M=""
for n in "$@"; do P="$P $n=${GLB[$n]}"; F="$F $n=${PLY[$n]}"; M="$M ${LAB[$n]}=${PLY[$n]}"; done
cd $SF
$PY s_compare.py photo $C/photo.json $P > $C/photo.log 2>&1 || echo "photo FAILED" >> $C/figs.log
$PY s_compare.py floor $C/floor.png $F > $C/floor.log 2>&1 || echo "floor FAILED" >> $C/figs.log
cd ../mvsa
IFS=$'\n'; ARGS=($(for n in "$@"; do echo "${LAB[$n]}=${PLY[$n]}"; done)); unset IFS
$PY m_meshview.py $C/meshview.jpg 625,1618,3299 "${ARGS[@]}" > $C/meshview.log 2>&1 || echo "meshview FAILED" >> $C/figs.log
echo "$(date '+%F %T') figs done $*" >> $C/figs.log

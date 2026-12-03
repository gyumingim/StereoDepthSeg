# 2026-12-03 c05pl steps 3-5: lift SAM planar masks to 3D, fit planes (chk / nl / full), GATE depth check, P1 fuse (fused_plnl, fused_pl). CPU only.
cd /home/system/scanner/StereoDepthSeg-gsmap/scan3d/realism; export PYTHONUNBUFFERED=1 OMP_NUM_THREADS=8 OPENBLAS_NUM_THREADS=8 MKL_NUM_THREADS=8 CUDA_VISIBLE_DEVICES=''
unset FUSE_EXCLUDE FUSE_FFS_DIR FUSE_MOGE_DIR FUSE_TWOSIDED
taskset -c 0-7 nice -n 10 /home/system/scanner/gsmap_env/venv/bin/python -W ignore r_c05pl_planes.py all

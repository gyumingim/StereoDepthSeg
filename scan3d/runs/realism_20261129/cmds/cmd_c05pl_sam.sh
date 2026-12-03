# 2026-12-03 c05pl step 2: SAM 3.1 image mode, planar prompts, all 494 keyframes (GPU, one job, nice 10)
cd /home/system/scanner/StereoDepthSeg-gsmap/scan3d/realism; export PYTHONUNBUFFERED=1 OMP_NUM_THREADS=8 HF_HUB_OFFLINE=1 TRANSFORMERS_OFFLINE=1
taskset -c 0-7 nice -n 10 /home/system/scanner/sam3_venv/bin/python -W ignore r_c05pl_sam.py

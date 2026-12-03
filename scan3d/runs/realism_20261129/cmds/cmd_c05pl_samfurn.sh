# 2026-12-03 c05pl P2 fix: SAM 3.1 image mode, furniture prompts, score >= 0.4, all 494 keyframes -> c05pl/sam_furn (GPU, one job, nice 10)
cd /home/system/scanner/StereoDepthSeg-gsmap/scan3d/realism; export PYTHONUNBUFFERED=1 OMP_NUM_THREADS=8 HF_HUB_OFFLINE=1 TRANSFORMERS_OFFLINE=1
export SAM_PROMPTS=shelf,cabinet,bookshelf,locker,desk,table,box,refrigerator,whiteboard,monitor,chair SAM_THR=0.4 SAM_OUT=/home/system/scanner/StereoDepthSeg-gsmap/scan3d/runs/realism_20261129/c05pl/sam_furn
taskset -c 0-7 nice -n 10 /home/system/scanner/sam3_venv/bin/python -W ignore r_c05pl_sam.py

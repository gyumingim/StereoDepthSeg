#!/bin/bash
# room1 step 1: SAM 3.1 window + person masks on all 494 dump_ba keyframes (the planar + furniture prompts already exist in
# runs/realism_20261129/c05pl/sam_masks (floor,wall,ceiling,door thr .5) and sam_furn (11 furniture prompts thr .4) -> reused, not recomputed).
S=/home/system/scanner/StereoDepthSeg-gsmap/scan3d
cd $S/realism
export HF_HUB_OFFLINE=1 TRANSFORMERS_OFFLINE=1 SAM_PROMPTS=window,person SAM_THR=0.5 SAM_OUT=$S/runs/room1_20261204/sam_extra
nice -n 10 /home/system/scanner/sam3_venv/bin/python r_c05pl_sam.py > $S/runs/room1_20261204/sam_extra.log 2>&1
echo "EXIT $?" >> $S/runs/room1_20261204/sam_extra.log

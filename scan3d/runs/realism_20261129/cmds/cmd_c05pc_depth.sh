# 2026-12-03 c05pc (EXPLORATORY): method C depth = PromptDA-L with prompt = conditioned MapAnything (as c05p C), all keyframes.
# depth_pda_condnl from the LEAK-FREE inputs/depth_mapany_condnl (twins), depth_pda_cond from inputs/depth_mapany_cond (full map). GPU, one job.
cd /home/system/scanner/StereoDepthSeg-gsmap/scan3d/realism; export PYTHONUNBUFFERED=1 OMP_NUM_THREADS=8 MKL_NUM_THREADS=8 OPENBLAS_NUM_THREADS=8 HF_HUB_OFFLINE=1 TORCH_HOME=/home/system/scanner/models_dc/torch_home_empty; set -e
PY="taskset -c 0-7 nice -n 10 $HOME/scanner/dc_venv/bin/python -I -W ignore r_c05pc_promptda.py"
run() { o=$2; [ -e $o/meta.json ] && { echo "exists $o"; return; }; $PY run $1 $o > $o.log 2>&1; tail -1 $o.log | cut -c1-400; }
run /home/system/scanner/StereoDepthSeg-gsmap/scan3d/runs/realism_20261129/inputs/depth_mapany_condnl /home/system/scanner/StereoDepthSeg-gsmap/scan3d/runs/realism_20261129/inputs/depth_pda_condnl
run /home/system/scanner/StereoDepthSeg-gsmap/scan3d/runs/realism_20261129/inputs/depth_mapany_cond /home/system/scanner/StereoDepthSeg-gsmap/scan3d/runs/realism_20261129/inputs/depth_pda_cond
echo ALLDONE

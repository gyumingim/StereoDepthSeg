# 2026-12-02 c05m2: MapAnything CONDITIONED depth on the NEW FFS (ffsonly_ba3/fused, MAPANY_FFS_DIR) = copy of cmd_c05m_depth.sh lines
# for inputs/depth_mapany(_nl) with only the FFS source and output dirs changed. win 32 stride 16 (as c05m). GPU, one job.
cd /home/system/scanner/StereoDepthSeg-gsmap/scan3d/realism; export PYTHONUNBUFFERED=1 OMP_NUM_THREADS=8 MKL_NUM_THREADS=8 MAPANY_FFS_DIR=/home/system/scanner/StereoDepthSeg-gsmap/scan3d/runs/gsmap_20261125_121801_v2/ffsonly_ba3/fused; set -e
[ -e $MAPANY_FFS_DIR/info.json ]
D=/home/system/scanner/StereoDepthSeg-gsmap/scan3d/runs/gsmap_20261125_121801_v2/ba_partners2/run/dump_ba; PY="taskset -c 0-7 nice -n 10 $HOME/scanner/mapany_venv/bin/python -W ignore r_mapany.py $D"
run() { o=$1; shift; [ -e $o/meta.json ] && { echo "exists $o"; return; }; $PY $o "$@" > $o.log 2>&1; tail -1 $o.log | cut -c1-300; grep -q ffsonly_ba3 $o/meta.json; }
run /home/system/scanner/StereoDepthSeg-gsmap/scan3d/runs/realism_20261129/inputs/depth_mapany_condnl --win 32 --exclude /home/system/scanner/StereoDepthSeg-gsmap/scan3d/runs/realism_20261129/ruler_v3/hold_frames.txt
run /home/system/scanner/StereoDepthSeg-gsmap/scan3d/runs/realism_20261129/inputs/depth_mapany_cond --win 32
echo ALLDONE

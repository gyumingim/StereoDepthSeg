cd /home/system/scanner/StereoDepthSeg-gsmap/scan3d/realism
export PYTHONUNBUFFERED=1 OMP_NUM_THREADS=8 MKL_NUM_THREADS=8
R=/home/system/scanner/StereoDepthSeg-gsmap/scan3d/runs/realism_20261129
echo "$(date '+%F %T') c05p START mapany cache" >> $R/run.log
taskset -c 0-7 nice -n 10 $HOME/scanner/mapany_venv/bin/python -W ignore r_c05p_mapany_cache.py $R/c05p/ma_cache > $R/c05p/ma_cache.log 2>&1
rc=$?; echo "$(date '+%F %T') c05p END mapany cache rc $rc" >> $R/run.log; exit $rc

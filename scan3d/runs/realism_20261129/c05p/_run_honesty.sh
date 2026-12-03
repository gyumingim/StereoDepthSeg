cd /home/system/scanner/StereoDepthSeg-gsmap/scan3d/realism
export PYTHONUNBUFFERED=1 OMP_NUM_THREADS=8 MKL_NUM_THREADS=8 OPENBLAS_NUM_THREADS=8 HF_HUB_OFFLINE=1 TORCH_HOME=/home/system/scanner/models_dc/torch_home_empty
R=/home/system/scanner/StereoDepthSeg-gsmap/scan3d/runs/realism_20261129
while pgrep -f r_c05p_mapany_cache > /dev/null; do sleep 20; done
grep -q CACHEDONE $R/c05p/ma_cache.log || { echo "cache not done"; exit 1; }
echo "$(date '+%F %T') c05p START honesty" >> $R/run.log
taskset -c 0-7 nice -n 10 $HOME/scanner/dc_venv/bin/python -I -W ignore r_c05p_honesty.py $R/c05p/honesty.json > $R/c05p/honesty.log 2>&1
rc=$?; echo "$(date '+%F %T') c05p END honesty rc $rc" >> $R/run.log; exit $rc

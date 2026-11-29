#!/bin/bash
# usage: run.sh <script.py> [args]  -> CPU job, nice 10, 8 cores, log in runs/compo2_20261129/logs/<script>.log
cd "$(dirname "$0")"
mkdir -p ../runs/compo2_20261129/logs
export OMP_NUM_THREADS=8 OPENBLAS_NUM_THREADS=8 MKL_NUM_THREADS=8 NUMEXPR_NUM_THREADS=8
PY=~/scanner/compo_env/trellis_venv/bin/python
log=../runs/compo2_20261129/logs/$(basename "$1" .py)${2:+_$2}.log
nice -n 10 taskset -c 0-7 $PY "$@" > "$log" 2>&1
echo "exit $?" >> "$log"
tail -5 "$log"
